#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/boolean.pb.h>
#include "formation_final/control.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <poll.h>
#include <cctype>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
using formation::Vec3;
using Odom=nav_msgs::msg::Odometry;


class TerminalKeyboard {
private:
    struct termios old_settings;
    bool active = false;

public:
    TerminalKeyboard() {

        if (!isatty(STDIN_FILENO))
            throw std::runtime_error(
                "Manual controller requires an interactive terminal"
            );

        if (tcgetattr(STDIN_FILENO, &old_settings) != 0)
            throw std::runtime_error("Cannot read terminal settings");

        struct termios new_settings = old_settings;

        new_settings.c_lflag &= ~(ICANON | ECHO);

        new_settings.c_cc[VMIN] = 0;
        new_settings.c_cc[VTIME] = 0;

        if (tcsetattr(STDIN_FILENO, TCSANOW,
                      &new_settings) != 0)
            throw std::runtime_error("Cannot configure keyboard");

        active = true;

        std::cout << "\nManual keyboard control started\n"
                  << "W/S: X direction\n"
                  << "A/D: Y direction\n"
                  << "R/F: Up and Down\n"
                  << "SPACE: Stop\n"
                  << "Q: Finish\n";
    }

    int readKey() {

        struct pollfd input;

        input.fd = STDIN_FILENO;
        input.events = POLLIN;
        input.revents = 0;

        if (poll(&input, 1, 0) > 0 &&
            (input.revents & POLLIN)) {

            unsigned char key;

            if (read(STDIN_FILENO, &key, 1) == 1)
                return std::tolower(key);
        }

        return -1;
    }

    ~TerminalKeyboard() {

        if (active)
            tcsetattr(STDIN_FILENO, TCSANOW,
                      &old_settings);
    }
};

class Controller : public rclcpp::Node {
 public:
  Controller() : Node("formation_controller"), start_(Clock::now()) {
    role_=declare_parameter<std::string>("role","follower1");
    if (role_!="leader" && role_!="follower1" && role_!="follower2")
      throw std::invalid_argument("role must be leader, follower1 or follower2");
    const auto world=declare_parameter<std::string>("world","formation_demo");
    pose_topic_="/world/"+world+"/pose/info";
    pose_service_="/world/"+world+"/set_pose";
    const auto topic=declare_parameter<std::string>("leader_topic","/formation_final/leader_state");
    kp_=declare_parameter<double>("kp",0.9);
    kd_=declare_parameter<double>("kd",0.12);
    speed_limit_=declare_parameter<double>("max_speed",1.5);
    if (kp_<=0 || kd_<0 || speed_limit_<=0)
      throw std::invalid_argument("controller gains / maximum speed invalid");
    offset_={declare_parameter<double>("offset_x",-2.0),
             declare_parameter<double>("offset_y",role_=="follower2"?-1.5:1.5),
             declare_parameter<double>("offset_z",0.0)};
    std::string log=declare_parameter<std::string>("log_path",role_+".csv");
    log_.open(log);
    if (!log_) throw std::runtime_error("Cannot open log: "+log);
    log_ << "wall_s,elapsed_s,phase,x,y,z,leader_x,leader_y,leader_z,"
            "leader_vx,leader_vy,leader_vz,error_m,cmd_vx,cmd_vy,cmd_vz,accepted\n";
    log_ << std::fixed << std::setprecision(6);
    if (!gz_.Subscribe(pose_topic_, &Controller::on_pose, this))
      throw std::runtime_error("Gazebo subscription failed: "+pose_topic_);
    if (role_=="leader") {
      pub_=create_publisher<Odom>(topic,rclcpp::QoS(10).reliable());
    } else {
      sub_=create_subscription<Odom>(topic,rclcpp::QoS(10).reliable(),
          [this](const Odom::SharedPtr msg){
            lp_={msg->pose.pose.position.x,msg->pose.pose.position.y,msg->pose.pose.position.z};
            lv_={msg->twist.twist.linear.x,msg->twist.twist.linear.y,msg->twist.twist.linear.z};
            leader_seen_=true;
            leader_received_=Clock::now();
          });
    }
    timer_=create_wall_timer(100ms,[this]{tick();});
    RCLCPP_INFO(get_logger(),"%s waiting for Gazebo feedback",role_.c_str());
  }
  ~Controller() override { gz_.Unsubscribe(pose_topic_); }

 private:
  void on_pose(const gz::msgs::Pose_V &msg) {
    for (const auto &p:msg.pose()) {
      if (p.name()!=role_) continue;   // Only own model feedback is retained.
      std::lock_guard<std::mutex> guard(mutex_);
      pos_={p.position().x(),p.position().y(),p.position().z()};
      pose_seen_=true;
      pose_received_=Clock::now();
      break;
    }
  }
  bool set_position(Vec3 v) {
    gz::msgs::Pose request;
    request.set_name(role_);
    auto *p=request.mutable_position();
    p->set_x(v.x); p->set_y(v.y); p->set_z(v.z);
    request.mutable_orientation()->set_w(1.0);
    gz::msgs::Boolean reply;
    bool result=false;
    const bool executed=gz_.Request(pose_service_,request,100u,reply,result);
    return executed && result && reply.data();
  }
  void record(double t,const char *phase,Vec3 p,Vec3 l,Vec3 lv,
              double error,Vec3 command,bool ok) {
    const double wall=std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    log_<<wall<<','<<t<<','<<phase<<','<<p.x<<','<<p.y<<','<<p.z<<','
        <<l.x<<','<<l.y<<','<<l.z<<','<<lv.x<<','<<lv.y<<','<<lv.z<<','
        <<error<<','<<command.x<<','<<command.y<<','<<command.z<<','<<ok<<'\n';
    log_.flush();
    if (++rows_%10==0)
      RCLCPP_INFO(get_logger(),"%s | %s | error %.4f m | leader vx %.3f m/s | command %s",
                  role_.c_str(),phase,error,lv.x,ok?"OK":"FAILED");
  }
  void tick() {
    const auto now=Clock::now();
    Vec3 current;
    bool fresh=false;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      fresh=pose_seen_ && now-pose_received_<800ms;
      current=pos_;
    }
    bool ready=fresh && (role_=="leader" ||
                 (leader_seen_ && now-leader_received_<800ms));
    if (!ready) {
      // No new position command on stale or missing observations.
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
                           "Waiting for fresh pose / leader state; no command sent");
      has_previous_=false;
      if (!started_ && now-start_>25s) {
        RCLCPP_ERROR(get_logger(),"Startup timed out. Check Gazebo is playing and model names.");
        failure_=true;
        rclcpp::shutdown();
      }
      return;
    }
    if (!started_) {
      started_=true;
      epoch_=now;
      origin_=current;
      RCLCPP_INFO(get_logger(),"%s started",role_.c_str());
    }
    double dt=0.1;
    if (has_previous_) {
      const double actual=std::chrono::duration<double>(now-prev_time_).count();
      if (actual>0.02 && actual<0.5) {
        dt=actual;
        velocity_=formation::limit(velocity_*0.65+(current-prev_pos_)*(0.35/dt),2.0);
      } else velocity_={};
    } else velocity_={};
    prev_time_=now;
    prev_pos_=current;
    has_previous_=true;
    const double t=std::chrono::duration<double>(now-epoch_).count();
    if (role_=="leader") {
      // 6 s stationary, 20 s at 0.5 m/s, 8 s stationary.
      Odom msg;
      msg.header.stamp=get_clock()->now();
      msg.header.frame_id="world";
      msg.child_frame_id="leader";
      msg.pose.pose.position.x=current.x; msg.pose.pose.position.y=current.y;
      msg.pose.pose.position.z=current.z; msg.pose.pose.orientation.w=1.0;
      msg.twist.twist.linear.x=velocity_.x; msg.twist.twist.linear.y=velocity_.y;
      msg.twist.twist.linear.z=velocity_.z;
      pub_->publish(msg);
      // Define the desired path relative to the starting position.
     // Zigzag trajectory
        // Manual keyboard trajectory
static TerminalKeyboard keyboard;

static Vec3 requested_velocity = {0, 0, 0};

static auto last_key_time = Clock::now();

static double hold_start = -1.0;

const double manual_speed = 0.5;

int key;

while ((key = keyboard.readKey()) != -1) {

    switch (key) {

        case 'w':
            requested_velocity = {manual_speed, 0, 0};
            break;

        case 's':
            requested_velocity = {-manual_speed, 0, 0};
            break;

        case 'a':
            requested_velocity = {0, manual_speed, 0};
            break;

        case 'd':
            requested_velocity = {0, -manual_speed, 0};
            break;

        case 'r':
            requested_velocity = {0, 0, manual_speed};
            break;

        case 'f':
            requested_velocity = {0, 0, -manual_speed};
            break;

        case ' ':
            requested_velocity = {0, 0, 0};
            break;

        case 'q':
            requested_velocity = {0, 0, 0};

            if (hold_start < 0.0)
                hold_start = t;

            break;

        default:
            continue;
    }

    last_key_time = now;
}

// Stop if no new keyboard command arrives
if (now - last_key_time > 400ms) {
    requested_velocity = {0, 0, 0};
}

// Limit manual demonstration duration
// if (t >= 126.0 && hold_start < 0.0) {
//     hold_start = t;
// }

Vec3 desired = current;

const char *phase = "manual";

if (hold_start >= 0.0) {

    requested_velocity = {0, 0, 0};
    phase = "hold";

} else if (t < 6.0) {

    desired = origin_;
    phase = "settle";

} else {

    // Calculate next position from keyboard velocity
    desired = current + requested_velocity * dt;

    // Limit the simulated operating area
    desired.x = std::clamp(
        desired.x, origin_.x - 15.0, origin_.x + 15.0
    );

    desired.y = std::clamp(
        desired.y, origin_.y - 15.0, origin_.y + 15.0
    );

    desired.z = std::clamp(
        desired.z, 1.0, 5.0
    );
}

// Calculate actual commanded velocity
Vec3 command = (desired - current) * (1.0 / dt);

// Send position to Gazebo
const bool ok = set_position(desired);

// Save simulation results
record(
    t, phase, current, current,
    velocity_, 0, command, ok
);

// Allow followers to settle before finishing
if (hold_start >= 0.0 && t - hold_start >= 8.0) {
    rclcpp::shutdown();
}
    } else {
      const Vec3 error=lp_+offset_-current;
      const Vec3 command=formation::control(current,velocity_,lp_,lv_,offset_,kp_,kd_,speed_limit_);
      const bool ok=set_position(current+command*dt);
      const char *phase=std::abs(lv_.x)>0.35?"moving":"stationary";
      record(t,phase,current,lp_,lv_,error.norm(),command,ok);
    }
  }

 public:
  bool failed() const { return failure_; }

 private:
  std::string role_,pose_topic_,pose_service_;
  double kp_=0,kd_=0,speed_limit_=0;
  Vec3 offset_,pos_,lp_,lv_,prev_pos_,velocity_,origin_;
  bool pose_seen_=false,leader_seen_=false,started_=false,has_previous_=false,failure_=false;
  size_t rows_=0;
  Clock::time_point start_,epoch_,prev_time_,pose_received_,leader_received_;
  std::mutex mutex_;
  std::ofstream log_;
  rclcpp::Publisher<Odom>::SharedPtr pub_;
  rclcpp::Subscription<Odom>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  gz::transport::Node gz_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<Controller>();
    rclcpp::spin(node);
    const bool failed=node->failed();
    if (rclcpp::ok()) rclcpp::shutdown();
    return failed?1:0;
  } catch (const std::exception &e) {
    std::cerr<<"Controller error: "<<e.what()<<'\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
