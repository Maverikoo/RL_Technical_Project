// kuka_pick_place: pick and place dei dischi di rifiuti con il KUKA iiwa.
//
// Ispirato a hospital/src/iiwa2_pick_kdl_node.cpp della repo
// cristy-mc/technical_project (Apache 2.0): stessa idea (catena KDL dal
// robot_description, comandi a iiwa_arm_controller, attach/detach con
// DetachableJoint, controllo dell'arrivo su joint_states).
// Differenze: IK completa (posizione + orientamento, ventosa sempre verso il basso)
// con KDL::ChainIkSolverPos_LMA, sequenza per i dischi e i fusti della cella.
//
// Interfaccia:
//   /kuka/pick_place/request  (std_msgs/String, in)   "disk_N llw", "disk_N ilw" oppure "disk_N auto"
//                                                     (auto = classe letta dal tag con la camera)
//   /kuka/pick_place/status   (std_msgs/String, out)  "idle" | "busy" | "done <classe>" | "error"
//   /kuka/aruco/detection     (std_msgs/String, in)   "<id> <classe>" dal nodo aruco_detector
//   /kuka/gripper/attach_N, /kuka/gripper/detach_N (std_msgs/Empty, out)
//   /kuka/iiwa_arm_controller/commands (std_msgs/Float64MultiArray, out)
//   /kuka/joint_states (sensor_msgs/JointState, in), /kuka/robot_description (std_msgs/String, in)
//   /kuka/aruco/pose (geometry_msgs/PoseStamped, in): posa del tag vista dalla camera; se use_aruco
//     e' attivo, il punto di presa e' calcolato da qui (portato nel frame "world" con le TF),
//     altrimenti si usa il punto fisso pick_xy / disk_top_z del YAML.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "kdl/chain.hpp"
#include "kdl/chainfksolverpos_recursive.hpp"
#include "kdl/chainiksolverpos_lma.hpp"
#include "kdl/frames.hpp"
#include "kdl/jntarray.hpp"
#include "kdl/tree.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;
using Joints = std::vector<double>;
struct Point {double x, y, z;};

class KukaPickPlace : public rclcpp::Node
{
public:
  KukaPickPlace()
  : Node("kuka_pick_place")
  {
    base_link_ = declare_parameter<std::string>("base_link", "world");
    tip_link_ = declare_parameter<std::string>("tip_link", "gripper_tcp");
    observe_q_ = declare_parameter<std::vector<double>>(
      "observe_q", {0.0, 0.546, 0.0, -0.826, 0.0, 1.770, 0.0});
    pick_xy_ = declare_parameter<std::vector<double>>("pick_xy", {0.55, 0.0});
    disk_top_z_ = declare_parameter<double>("disk_top_z", 0.384);
    approach_h_ = declare_parameter<double>("approach_height", 0.10);
    drum_xy_["llw"] = declare_parameter<std::vector<double>>("drum_llw_xy", {0.0, 0.45});
    drum_xy_["ilw"] = declare_parameter<std::vector<double>>("drum_ilw_xy", {0.0, -0.45});
    drum_rim_z_ = declare_parameter<double>("drum_rim_z", 0.50);
    disk_h_ = declare_parameter<double>("disk_height", 0.12);
    release_clearance_ = declare_parameter<double>("release_clearance", 0.03);
    place_approach_ = declare_parameter<double>("place_approach", 0.02);
    lift_radius_ = declare_parameter<double>("lift_radius", 0.40);
    transfer_z_ = declare_parameter<double>("transfer_z", 0.68);
    max_speed_ = declare_parameter<double>("max_joint_speed", 0.6);
    min_time_ = declare_parameter<double>("min_move_time", 1.5);
    arrival_tol_ = declare_parameter<double>("arrival_tolerance", 0.03);
    arrival_timeout_ = declare_parameter<double>("arrival_timeout", 15.0);
    use_aruco_ = declare_parameter<bool>("use_aruco", true);
    aruco_max_age_ = declare_parameter<double>("aruco_max_age", 2.0);
    world_frame_ = declare_parameter<std::string>("world_frame", "world");
    search_offsets_ = declare_parameter<std::vector<double>>(
      "search_offsets", {0.12, 0.0, -0.12, 0.0, 0.0, 0.12, 0.0, -0.12,
        0.10, 0.10, 0.10, -0.10, -0.10, 0.10, -0.10, -0.10});
    search_z_ = declare_parameter<double>("search_z", 0.554);
    search_wait_ = declare_parameter<double>("search_wait", 1.0);
    camera_offset_ = declare_parameter<double>("camera_offset", 0.06);

    // TF: per portare la posa del tag dal frame della camera al frame del mondo
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    joint_names_ = {"joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6", "joint_a7"};
    q_min_ = {-2.90, -2.03, -2.90, -2.03, -2.90, -2.03, -2.99};
    q_max_ = {2.90, 2.03, 2.90, 2.03, 2.90, 2.03, 2.99};

    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/kuka/iiwa_arm_controller/commands", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/kuka/pick_place/status", 10);
    for (int n = 1; n <= 4; ++n) {
      const std::string name = "disk_" + std::to_string(n);
      attach_pubs_[name] = create_publisher<std_msgs::msg::Empty>("/kuka/gripper/attach_" + std::to_string(n), 10);
      detach_pubs_[name] = create_publisher<std_msgs::msg::Empty>("/kuka/gripper/detach_" + std::to_string(n), 10);
    }

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/kuka/joint_states", 10, std::bind(&KukaPickPlace::jointStateCb, this, std::placeholders::_1));
    // robot_description e' pubblicato una volta sola con QoS "transient local"
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/kuka/robot_description", rclcpp::QoS(1).transient_local(),
      std::bind(&KukaPickPlace::descriptionCb, this, std::placeholders::_1));
    aruco_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/kuka/aruco/pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(aruco_mutex_);
        last_tag_ = *msg;
        has_tag_ = true;
      });
    det_sub_ = create_subscription<std_msgs::msg::String>(
      "/kuka/aruco/detection", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        std::istringstream ds(msg->data);
        std::string id, c;
        ds >> id >> c;
        std::lock_guard<std::mutex> lock(aruco_mutex_);
        last_cls_ = c;
        last_cls_time_ = now();
      });
    req_sub_ = create_subscription<std_msgs::msg::String>(
      "/kuka/pick_place/request", 10, std::bind(&KukaPickPlace::requestCb, this, std::placeholders::_1));

    publishStatus("idle");
    RCLCPP_INFO(get_logger(), "In attesa di /kuka/robot_description e /kuka/joint_states...");
  }

  ~KukaPickPlace() override
  {
    if (worker_.joinable()) {worker_.join();}
  }

private:
  void descriptionCb(const std_msgs::msg::String::SharedPtr msg)
  {
    if (has_chain_) {return;}
    KDL::Tree tree;
    if (!kdl_parser::treeFromString(msg->data, tree)) {
      RCLCPP_ERROR(get_logger(), "Impossibile costruire l'albero KDL dal robot_description");
      return;
    }
    if (!tree.getChain(base_link_, tip_link_, chain_)) {
      RCLCPP_ERROR(get_logger(), "Catena KDL %s -> %s non trovata", base_link_.c_str(), tip_link_.c_str());
      return;
    }
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    ik_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_, 1e-5, 500, 1e-15);
    has_chain_ = true;
    RCLCPP_INFO(get_logger(), "Catena KDL pronta: %s -> %s, %u giunti",
      base_link_.c_str(), tip_link_.c_str(), chain_.getNrOfJoints());
  }

  void jointStateCb(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    Joints q(7, 0.0);
    int found = 0;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      for (size_t j = 0; j < msg->name.size(); ++j) {
        if (msg->name[j] == joint_names_[i] && j < msg->position.size()) {
          q[i] = msg->position[j];
          ++found;
        }
      }
    }
    if (found == 7) {
      std::lock_guard<std::mutex> lock(q_mutex_);
      q_current_ = q;
      has_js_ = true;
    }
  }

  void requestCb(const std_msgs::msg::String::SharedPtr msg)
  {
    std::istringstream ss(msg->data);
    std::string disk, cls;
    ss >> disk >> cls;
    if (!attach_pubs_.count(disk) || (!drum_xy_.count(cls) && cls != "auto")) {
      RCLCPP_ERROR(get_logger(), "Richiesta non valida '%s' (atteso: 'disk_N llw|ilw|auto')", msg->data.c_str());
      publishStatus("error");
      return;
    }
    if (busy_.exchange(true)) {
      RCLCPP_WARN(get_logger(), "Occupato: richiesta '%s' ignorata", msg->data.c_str());
      return;
    }
    if (worker_.joinable()) {worker_.join();}
    worker_ = std::thread([this, disk, cls]() mutable {
        const bool ok = executePickPlace(disk, cls);
        publishStatus(ok ? "done " + cls : "error");
        busy_ = false;
      });
  }

  bool executePickPlace(const std::string & disk, std::string & cls)
  {
    publishStatus("busy");
    if (!has_chain_ || !has_js_) {
      RCLCPP_ERROR(get_logger(), "Catena KDL o joint_states non ancora disponibili");
      return false;
    }
    RCLCPP_INFO(get_logger(), "=== Pick and place: %s -> fusto %s ===", disk.c_str(), cls.c_str());

    double px = pick_xy_[0], py = pick_xy_[1], top_z = disk_top_z_;
    locateDisk(px, py, top_z);
    // classe letta dal tag: l'ultima rilevazione del nodo aruco_detector, se recente
    if (cls == "auto") {
      std::lock_guard<std::mutex> lock(aruco_mutex_);
      const double age = (now() - last_cls_time_).seconds();
      if (last_cls_.empty() || !drum_xy_.count(last_cls_) || age > aruco_max_age_ + search_wait_) {
        RCLCPP_ERROR(get_logger(), "Classe del disco non letta dalla camera: interrompo");
        return false;
      }
      cls = last_cls_;
      RCLCPP_INFO(get_logger(), "Classe letta dal tag: %s", cls.c_str());
    }
    const double dx = drum_xy_[cls][0], dy = drum_xy_[cls][1];
    const double release_z = drum_rim_z_ + disk_h_ + release_clearance_;

    const double ang_pick = std::atan2(py, px);
    const Point p_pre{px, py, top_z + approach_h_};
    const Point p_grasp{px, py, top_z + 0.005};
    const Point p_lift{lift_radius_ * std::cos(ang_pick), lift_radius_ * std::sin(ang_pick), transfer_z_};
    const Point p_above{dx, dy, release_z + place_approach_};
    const Point p_release{dx, dy, release_z};

    Joints q_pre;
    if (!solveIK(p_pre.x, p_pre.y, p_pre.z, observe_q_, q_pre)) {return false;}
    RCLCPP_INFO(get_logger(), "[1/9] Sopra il disco");
    if (!moveTo(q_pre)) {return false;}
    RCLCPP_INFO(get_logger(), "[2/9] Discesa sul disco");
    if (!moveCartesian(p_pre, p_grasp, 2.0)) {return false;}
    hold(currentTarget(), 0.5);
    RCLCPP_INFO(get_logger(), "[3/9] Aggancio %s", disk.c_str());
    publishRepeated(attach_pubs_[disk]);
    hold(currentTarget(), 0.5);
    RCLCPP_INFO(get_logger(), "[4/9] Risalita");
    if (!moveCartesian(p_grasp, p_pre, 2.0)) {return false;}
    RCLCPP_INFO(get_logger(), "[5/9] Sollevamento");
    if (!moveCartesian(p_pre, p_lift, 2.5)) {return false;}
    RCLCPP_INFO(get_logger(), "[6/9] Sopra il fusto %s", cls.c_str());
    if (!moveCartesian(p_lift, p_above, 4.0)) {return false;}
    RCLCPP_INFO(get_logger(), "[7/9] Discesa sul fusto");
    if (!moveCartesian(p_above, p_release, 1.5)) {return false;}
    hold(currentTarget(), 0.5);
    RCLCPP_INFO(get_logger(), "[8/9] Sgancio %s", disk.c_str());
    publishRepeated(detach_pubs_[disk]);
    hold(currentTarget(), 1.0);
    RCLCPP_INFO(get_logger(), "[9/9] Ritorno alla posa di osservazione");
    if (!moveCartesian(p_release, p_lift, 2.5)) {return false;}
    if (!moveTo(observe_q_)) {return false;}
    RCLCPP_INFO(get_logger(), "=== Fatto: %s nel fusto %s ===", disk.c_str(), cls.c_str());
    return true;
  }
  
  void locateDisk(double & x, double & y, double & top_z)
  {
    if (!use_aruco_) {
      RCLCPP_INFO(get_logger(), "use_aruco = false: punto di presa fisso (%.3f, %.3f)", x, y);
      return;
    }
    geometry_msgs::msg::PoseStamped w;
    // 1) il tag e' gia' visibile dalla posa di osservazione?
    if (tagInWorld(now() - rclcpp::Duration::from_seconds(aruco_max_age_), w) ||
      // 2) altrimenti il braccio lo cerca spostando la camera intorno al punto di arrivo
      searchTag(w))
    {
      x = w.pose.position.x;
      y = w.pose.position.y;
      top_z = w.pose.position.z;
      RCLCPP_INFO(get_logger(), "Disco trovato dalla camera in (%.3f, %.3f), faccia superiore a z = %.3f",
        x, y, top_z);
      return;
    }
    // 3) niente tag: punto fisso del YAML
    RCLCPP_WARN(get_logger(), "Tag non trovato: uso il punto di presa fisso (%.3f, %.3f)", x, y);
  }

  // Ultima posa del tag, se e' piu' recente di newer_than, portata nel frame del mondo
  // e plausibile (vicina al punto di arrivo del fra2mo). Il centro del tag e' il centro
  // della faccia superiore del disco.
  bool tagInWorld(const rclcpp::Time & newer_than, geometry_msgs::msg::PoseStamped & out)
  {
    geometry_msgs::msg::PoseStamped tag;
    {
      std::lock_guard<std::mutex> lock(aruco_mutex_);
      if (!has_tag_) {return false;}
      tag = last_tag_;
    }
    if (rclcpp::Time(tag.header.stamp) < newer_than) {return false;}
    try {
      out = tf_buffer_->transform(tag, world_frame_, tf2::durationFromSec(1.0));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "TF non disponibile (%s)", e.what());
      return false;
    }
    const double dx = out.pose.position.x - pick_xy_[0], dy = out.pose.position.y - pick_xy_[1];
    if (std::hypot(dx, dy) > 0.30 || out.pose.position.z < 0.2 || out.pose.position.z > 0.6) {
      RCLCPP_WARN(get_logger(), "Posa del tag non plausibile (%.3f, %.3f, %.3f)",
        out.pose.position.x, out.pose.position.y, out.pose.position.z);
      return false;
    }
    return true;
  }

  // Ricerca del tag: la camera (ventosa verso il basso, quota search_z) viene spostata
  // nelle pose search_offsets intorno al punto di arrivo del fra2mo, una alla volta.
  // Dopo ogni spostamento aspetta search_wait secondi un'immagine nuova; si ferma appena
  // vede il tag.
  bool searchTag(geometry_msgs::msg::PoseStamped & out)
  {
    if (search_offsets_.size() < 2) {return false;}
    RCLCPP_INFO(get_logger(), "Tag non visibile: inizio la ricerca (%zu pose)", search_offsets_.size() / 2);
    for (size_t k = 0; k + 1 < search_offsets_.size(); k += 2) {
      // punto che deve stare SOTTO LA CAMERA
      const double sx = pick_xy_[0] + search_offsets_[k], sy = pick_xy_[1] + search_offsets_[k + 1];
      // La camera e' camera_offset davanti alla ventosa lungo l'asse x del TCP, che dipende
      // dalla rotazione (yaw) scelta. Per ogni yaw possibile la ventosa viene spostata
      // indietro di camera_offset, cosi' e' la CAMERA a trovarsi sopra (sx, sy).
      Joints q;
      bool ok = false;
      const double a = std::atan2(sy, sx);
      for (const double yaw : {a, a + M_PI_2, a - M_PI_2, a + M_PI}) {
        const double tx = sx - camera_offset_ * std::cos(yaw), ty = sy - camera_offset_ * std::sin(yaw);
        if (solveIK(tx, ty, search_z_, currentTarget(), q, false, yaw)) {ok = true; break;}
      }
      if (!ok) {
        RCLCPP_WARN(get_logger(), "Posa di ricerca %zu non raggiungibile, la salto", k / 2 + 1);
        continue;
      }
      RCLCPP_INFO(get_logger(), "Ricerca %zu/%zu: camera verso (%.2f, %.2f)",
        k / 2 + 1, search_offsets_.size() / 2, sx, sy);
      if (!moveTo(q, 1.5)) {continue;}
      const rclcpp::Time arrived = now();
      hold(q, search_wait_);
      if (tagInWorld(arrived, out)) {
        RCLCPP_INFO(get_logger(), "Tag trovato alla posa di ricerca %zu", k / 2 + 1);
        return true;
      }
    }
    return false;
  }

  // ------------------------------------------------------------ cinematica
  // IK completa: TCP in (x, y, z), ventosa (asse z del TCP) verso il basso.
  // fixed_yaw: se valido (non NaN) prova solo quella rotazione attorno all'asse della ventosa
  bool solveIK(double x, double y, double z, const Joints & preferred_seed, Joints & out, bool verbose = true,
    double fixed_yaw = std::numeric_limits<double>::quiet_NaN())
  {
    // Seed: oltre a quelli dati, posture tipiche con il giunto 1 gia' girato verso il punto
    const double a1 = std::atan2(y, x);
    std::vector<Joints> seeds = {preferred_seed, observe_q_, currentQ()};
    for (const Joints & shape : std::vector<Joints>{
        {0.0, 0.546, 0.0, -0.826, 0.0, 1.770, 0.0},
        {0.0, 0.3, 0.0, -1.2, 0.0, 1.6, 0.0},
        {0.0, 0.1, 0.0, -1.6, 0.0, 1.4, 0.0},
        {0.0, 0.8, 0.0, -0.8, 0.0, 1.5, 0.0}})
    {
      Joints s = shape;
      s[0] = a1;
      seeds.push_back(s);
    }
    // La rotazione attorno all'asse della ventosa e' libera (il disco e' rotondo):
    // si provano piu' angoli, il primo e' quello allineato al giunto 1.
    std::vector<double> yaws = {a1, a1 + M_PI_2, a1 - M_PI_2, a1 + M_PI, 0.0};
    if (!std::isnan(fixed_yaw)) {yaws = {fixed_yaw};}
    for (const double yaw : yaws) {
    const KDL::Frame target(KDL::Rotation::RPY(M_PI, 0.0, yaw), KDL::Vector(x, y, z));
    for (const auto & s : seeds) {
      KDL::JntArray q_init(7), q_out(7);
      for (int i = 0; i < 7; ++i) {q_init(i) = s[i];}
      if (ik_->CartToJnt(q_init, target, q_out) < 0) {continue;}
      Joints q(7);
      bool in_limits = true;
      for (int i = 0; i < 7; ++i) {
        q[i] = std::remainder(q_out(i), 2.0 * M_PI);   // riporta in [-pi, pi]
        if (q[i] < q_min_[i] || q[i] > q_max_[i]) {in_limits = false;}
      }
      if (!in_limits) {continue;}
      // verifica con la cinematica diretta
      KDL::Frame f;
      KDL::JntArray qa(7);
      for (int i = 0; i < 7; ++i) {qa(i) = q[i];}
      fk_->JntToCart(qa, f);
      const double err = (f.p - target.p).Norm();
      if (err > 0.005) {continue;}
      out = q;
      if (verbose) {
        RCLCPP_INFO(get_logger(), "IK ok per (%.3f, %.3f, %.3f), errore %.4f m", x, y, z, err);
      }
      return true;
    }
    }
    if (verbose) {
      RCLCPP_ERROR(get_logger(), "IK senza soluzione per (%.3f, %.3f, %.3f)", x, y, z);
    }
    return false;
  }

  // ------------------------------------------------------------ movimento
  // Percorso cartesiano da a a b: interpolazione in coordinate cilindriche attorno
  // alla base (raggio, angolo, quota), IK per ogni punto con seed il punto precedente,
  // poi esecuzione dei punti in sequenza a tempo simulato.
  bool moveCartesian(const Point & a, const Point & b, double duration, int steps = 25)
  {
    const double ra = std::hypot(a.x, a.y), rb = std::hypot(b.x, b.y);
    const double ta = std::atan2(a.y, a.x);
    double tb = std::atan2(b.y, b.x);
    if (tb - ta > M_PI) {tb -= 2 * M_PI;}
    if (tb - ta < -M_PI) {tb += 2 * M_PI;}
    // se uno dei due punti e' sull'asse della base l'angolo non conta: usa l'altro
    const double t0 = (ra < 1e-3) ? tb : ta, t1 = (rb < 1e-3) ? ta : tb;

    std::vector<Joints> path;
    Joints seed = currentTarget();
    for (int k = 1; k <= steps; ++k) {
      const double s = static_cast<double>(k) / steps;
      const double r = ra + s * (rb - ra), t = t0 + s * (t1 - t0), z = a.z + s * (b.z - a.z);
      Joints q;
      if (!solveIK(r * std::cos(t), r * std::sin(t), z, seed, q, false)) {
        RCLCPP_ERROR(get_logger(), "Percorso cartesiano interrotto al punto %d/%d", k, steps);
        return false;
      }
      path.push_back(q);
      seed = q;
    }
    // esecuzione: interpolazione lineare tra i punti del percorso, a tempo simulato
    const Joints start = currentTarget();
    const rclcpp::Time time0 = now();
    while (rclcpp::ok()) {
      const double s = std::min(1.0, (now() - time0).seconds() / duration);
      const double f = s * steps;             // posizione lungo il percorso
      const int i = std::min(steps - 1, static_cast<int>(f));
      const double u = f - i;
      const Joints & qa = (i == 0) ? start : path[i - 1];
      const Joints & qb = path[i];
      Joints q(7);
      for (int j = 0; j < 7; ++j) {q[j] = qa[j] + u * (qb[j] - qa[j]);}
      publishCommand(q);
      if (s >= 1.0) {break;}
      std::this_thread::sleep_for(10ms);
    }
    publishCommand(path.back());
    return waitForArrival(path.back());
  }

  // Interpolazione lineare nei giunti, a tempo simulato: si adatta al real time factor.
  bool moveTo(const Joints & target, double min_time = -1.0)
  {
    const Joints start = currentQ();
    double max_dq = 0.0;
    for (int i = 0; i < 7; ++i) {max_dq = std::max(max_dq, std::fabs(target[i] - start[i]));}
    const double duration = std::max(min_time > 0 ? min_time : min_time_, max_dq / max_speed_);

    const rclcpp::Time t0 = now();
    while (rclcpp::ok()) {
      const double t = (now() - t0).seconds();
      const double s = std::min(1.0, t / duration);
      const double a = 0.5 - 0.5 * std::cos(M_PI * s);   // partenza e arrivo dolci
      Joints q(7);
      for (int i = 0; i < 7; ++i) {q[i] = start[i] + a * (target[i] - start[i]);}
      publishCommand(q);
      if (s >= 1.0) {break;}
      std::this_thread::sleep_for(10ms);
    }
    return waitForArrival(target);
  }

  bool waitForArrival(const Joints & target)
  {
    const rclcpp::Time t0 = now();
    while (rclcpp::ok() && (now() - t0).seconds() < arrival_timeout_) {
      const Joints q = currentQ();
      double err = 0.0;
      for (int i = 0; i < 7; ++i) {err = std::max(err, std::fabs(q[i] - target[i]));}
      if (err < arrival_tol_) {return true;}
      publishCommand(target);
      std::this_thread::sleep_for(20ms);
    }
    RCLCPP_ERROR(get_logger(), "Il braccio non e' arrivato alla posa entro %.1f s", arrival_timeout_);
    return false;
  }

  void hold(const Joints & q, double seconds)
  {
    const rclcpp::Time t0 = now();
    while (rclcpp::ok() && (now() - t0).seconds() < seconds) {
      publishCommand(q);
      std::this_thread::sleep_for(20ms);
    }
  }

  // ------------------------------------------------------------ utilita'
  Joints currentQ()
  {
    std::lock_guard<std::mutex> lock(q_mutex_);
    return q_current_;
  }

  // ultimo comando mandato al controller (= dove il braccio sta andando)
  Joints currentTarget()
  {
    std::lock_guard<std::mutex> lock(q_mutex_);
    return last_cmd_.empty() ? q_current_ : last_cmd_;
  }

  void publishCommand(const Joints & q)
  {
    {
      std::lock_guard<std::mutex> lock(q_mutex_);
      last_cmd_ = q;
    }
    std_msgs::msg::Float64MultiArray msg;
    msg.data = q;
    cmd_pub_->publish(msg);
  }

  void publishRepeated(const rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr & pub)
  {
    std_msgs::msg::Empty e;
    for (int i = 0; i < 10; ++i) {
      pub->publish(e);
      std::this_thread::sleep_for(50ms);
    }
  }

  void publishStatus(const std::string & s)
  {
    std_msgs::msg::String msg;
    msg.data = s;
    status_pub_->publish(msg);
  }

  // parametri
  std::string base_link_, tip_link_;
  Joints observe_q_, pick_xy_;
  std::map<std::string, Joints> drum_xy_;
  double disk_top_z_, approach_h_, drum_rim_z_, disk_h_, release_clearance_, place_approach_;
  double lift_radius_, transfer_z_;
  bool use_aruco_;
  std::vector<double> search_offsets_;
  double search_z_, search_wait_, camera_offset_;
  double aruco_max_age_;
  std::string world_frame_;

  // visione + TF
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::mutex aruco_mutex_;
  geometry_msgs::msg::PoseStamped last_tag_;
  bool has_tag_{false};
  std::string last_cls_;
  rclcpp::Time last_cls_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr det_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr aruco_sub_;
  double max_speed_, min_time_, arrival_tol_, arrival_timeout_;
  std::vector<std::string> joint_names_;
  Joints q_min_, q_max_;

  // KDL
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> ik_;
  std::atomic<bool> has_chain_{false};

  // stato
  std::mutex q_mutex_;
  Joints q_current_ = Joints(7, 0.0);
  Joints last_cmd_;
  std::atomic<bool> has_js_{false};
  std::atomic<bool> busy_{false};
  std::thread worker_;

  // ROS
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> attach_pubs_, detach_pubs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_, req_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<KukaPickPlace>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
