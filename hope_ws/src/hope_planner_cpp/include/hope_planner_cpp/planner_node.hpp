#pragma once

#include "hope_planner_cpp/audit_logger.hpp"
#include "a3_deploy/session_home_contract.hpp"
#include "hope_planner_cpp/ball_y_filter.hpp"
#include "hope_planner_cpp/batch_physics_estimator.hpp"
#include "hope_planner_cpp/flight_packet.hpp"
#include "hope_planner_cpp/incoming_trajectory.hpp"
#include "hope_planner_cpp/post_net_one_shot.hpp"
#include "hope_planner_cpp/question_bank_fixture.hpp"
#include "hope_planner_cpp/racket_target_planner.hpp"
#include "hope_planner_cpp/reach_permission.hpp"
#include "hope_planner_cpp/session_home_reference.hpp"
#include "hope_planner_cpp/runtime_plane_reference.hpp"
#include "hope_planner_cpp/schema2_packer.hpp"
#include "hope_planner_cpp/schema3_packer.hpp"
#include "hope_planner_cpp/spin_estimator.hpp"
#include "hope_planner_cpp/spsc_ring.hpp"
#include "hope_planner_cpp/trajectory_predictor.hpp"
#include "hope_planner_cpp/future_contact_predictor.hpp"
#include "hope_planner_cpp/target_turn_guard.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <hope_msgs/msg/ball_flight_packet.hpp>
#include <hope_msgs/msg/racket_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace hope_planner_cpp {

class PlannerNode final : public rclcpp::Node {
 public:
  explicit PlannerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PlannerNode() override;

 private:
  struct BaseSnapshot {
    Vec3 position = Vec3::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    std::uint64_t calibration_id = 0, world_id = 0;
    bool orientation_valid = false;
    bool valid = false;
    std::int64_t receipt_steady_ns = 0;
    std::int64_t source_stamp_ns = 0;
    // Audit only. Wall-clock source age includes clock offset; receipt gaps use steady time.
    std::int64_t receipt_wall_ns = 0;
    double receive_gap_ms = std::numeric_limits<double>::quiet_NaN();
    double source_gap_ms = std::numeric_limits<double>::quiet_NaN();
    double max_receive_gap_ms = 0.0;
    std::uint64_t received = 0;
    std::uint64_t invalid = 0;
  };

  struct CalibrationSample {
    std::int64_t receipt_steady_ns = 0;
    double base_x = 0.0;
  };

  void ball_callback(const geometry_msgs::msg::PoseArray::SharedPtr message);
  void flight_packet_callback(
      const hope_msgs::msg::BallFlightPacket::SharedPtr message);
  void base_flat_callback(const std_msgs::msg::Float64MultiArray::SharedPtr message);
  void robot_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void solver_loop() noexcept;
  void publish_solve(
      const BallSample& latest_sample,
      const BallState& state,
      const StrikeTarget& strike,
      const RacketCommand& command,
      double swing_sign,
      const SolveAudit& audit,
      const SpinShadowAudit& spin_shadow,
      const PostNetOneShotEvent& one_shot_event,
      std::int64_t solve_finished_steady_ns) noexcept;
  void publish_diagnostics() noexcept;
  void poll_calibration_request() noexcept;
  std::pair<bool, std::string> calibrate_x_hit() noexcept;
  void add_base_sample(double base_x, std::int64_t receipt_steady_ns) noexcept;
  void set_base_snapshot(const BaseSnapshot& snapshot) noexcept;
  BaseSnapshot base_snapshot() const noexcept;
  bool try_take_flight_packet(TrajectorySnapshot& snapshot) noexcept;
  bool has_pending_flight_packet() const noexcept;
  std::size_t flight_packet_queue_depth() const noexcept;
  double select_swing_sign(
      double intercept_y, double base_x, double base_y) noexcept;
  double active_x_hit() const noexcept;

  static std::int64_t steady_now_ns() noexcept;
  static std::int64_t wall_now_ns() noexcept;

  BallPhysics physics_;
  TableParams table_;
  PlannerConfig planner_config_;
  // Written and read only on the solver thread, once per packet.
  bool return_spin_v1_enabled_ = false;
  int solve_return_spin_mode_ = 0;  // 0 native, 1 prior, 2 fused, 3 fallback
  Vec3 solve_effective_spin_ = Vec3::Zero();
  double solve_spin_observe_ms_ = 0.;
  EstimatorConfig estimator_config_;
  SpinEstimatorConfig spin_estimator_config_;
  FutureContactConfig future_contact_config_;
  std::unique_ptr<FutureContactPredictor> future_contact_predictor_;
  IncomingTrajectoryConfig incoming_trajectory_config_;
  std::unique_ptr<BatchPhysicsEstimator> estimator_;
  std::unique_ptr<SpinEstimator> spin_estimator_;
  std::unique_ptr<TrajectoryPredictor> predictor_;
  std::unique_ptr<TrajectoryPredictor> post_net_predictor_;
  std::unique_ptr<RacketTargetPlanner> target_planner_;
  std::unique_ptr<IncomingTrajectory> incoming_trajectory_;
  std::unique_ptr<QuestionBankFixture> question_fixture_;

  SpscRing<BallSample, kInputRingCapacity> input_ring_;
  LatestSnapshotMailbox snapshot_mailbox_;
  FlightPacketDeduplicator flight_packet_deduplicator_{256};
  mutable std::mutex flight_packet_mutex_;
  std::deque<TrajectorySnapshot> flight_packet_queue_;
  std::mutex wake_mutex_;
  std::condition_variable wake_condition_;
  std::thread solver_thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> estimator_reset_requested_{false};
  std::atomic<bool> trajectory_reset_requested_{false};

  mutable std::mutex base_mutex_;
  BaseSnapshot base_;
  a3_deploy::SessionHomeMailbox shared_home_; // guarded by base_mutex_
  a3_deploy::SessionHomeReceipt solve_home_; // solver thread only
  bool solve_home_valid_ = false;
  bool solve_posture_stable_ = false;
  std::atomic<double> hit_speed_scale_{1.0};
  std::string hit_speed_scale_state_file_;
  std::atomic<double> last_command_hit_speed_scale_{NAN};
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr hit_speed_scale_service_;
  // Serialize live updates from Stage 3 input selection through publication.
  std::mutex flight_time_publish_mutex_;
  std::atomic<double> flight_time_override_s_{NAN};
  double solve_flight_time_s_ = NAN; // solver thread only
  std::atomic<double> last_command_flight_time_requested_s_{NAN};
  std::atomic<double> last_command_flight_time_s_{NAN};
  std::string flight_time_state_file_;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr flight_time_service_;
  RuntimePlaneReference runtime_plane_;
  PlaneSelection solve_plane_; // solver thread only
  std::uint64_t plane_flight_counter_ = 0;
  bool runtime_plane_configurable_ = false;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr plane_mode_service_;
  double session_home_max_age_s_ = 0.5;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr home_subscription_;
  std::atomic<std::uint64_t> target_turn_evaluations_{0};
  std::atomic<std::uint64_t> base_pose_age_exceeded_commands_{0};
  std::atomic<std::uint64_t> base_receipt_stale_rejections_{0};
  std::atomic<std::uint64_t> base_source_stale_rejections_{0};
  std::uint64_t health_previous_base_received_ = 0;
  std::mutex calibration_mutex_;
  std::deque<CalibrationSample> calibration_samples_;

  Schema2Packer schema2_packer_;
  // The trajectory epoch of the last valid wire command: packets of the same epoch (a streaming
  // packetizer) are revisions of one flight, a new epoch is a new physical flight.
  std::uint64_t last_wire_epoch_ = 0;
  // TEST ONLY (Gate3): the strike the Planner believes is off by Gaussian errors in arrival time, y and z
  // (s, m, m at 0.40 s of notice; one draw per trajectory epoch), as the real predictions are. Zero = off.
  std::vector<double> test_prediction_error_{0.0, 0.0, 0.0};
  bool test_prediction_error_stream_ = false;
  std::unique_ptr<AuditLogger> audit_logger_;
  std::unique_ptr<AuditLogger> flight_packet_audit_logger_;

  rclcpp::CallbackGroup::SharedPtr ball_callback_group_;
  rclcpp::CallbackGroup::SharedPtr base_callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr ball_subscription_;
  rclcpp::Subscription<hope_msgs::msg::BallFlightPacket>::SharedPtr
      flight_packet_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr base_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr runner_home_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_subscription_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr flat_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr base_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr serve_ball_publisher_;
  rclcpp::Publisher<hope_msgs::msg::RacketCommand>::SharedPtr typed_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr hit_plane_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibration_service_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr calibration_timer_;

  int ball_pose_index_ = 0;
  int input_qos_depth_ = 64;
  double solve_period_s_ = 0.033;
  double expected_mocap_hz_ = 150.0;
  double policy_z_offset_ = 0.76;
  double x_hit_bh_delta_ = 0.0;
  bool x_hit_follow_robot_ = false;
  double x_hit_offset_ = 0.65;
  double x_hit_min_ = -0.30;
  double x_hit_max_ = 0.30;
  std::atomic<double> x_hit_fh_{0.15};
  std::atomic<bool> x_hit_calibrated_{false};
  bool require_x_hit_calibration_audit_ = false;
  double x_hit_calibration_offset_ = 0.58;
  double x_hit_calibration_window_s_ = 0.5;
  double x_hit_calibration_max_age_s_ = 0.2;
  int x_hit_calibration_min_samples_ = 10;
  double x_hit_calibration_max_span_m_ = 0.01;
  bool x_hit_freeze_session_home_ = false;
  std::string x_hit_request_file_;
  std::string x_hit_status_file_;
  std::string session_id_;
  bool post_net_one_shot_enabled_ = true;
  double max_target_turn_deg_ = 40.0;
  BallYFilter ball_y_filter_;
  std::string ball_y_filter_state_file_;
  std::mutex ball_y_filter_publish_mutex_;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr ball_y_filter_service_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr ball_y_filter_markers_publisher_;
  std::atomic<std::uint64_t> ball_y_filter_rejections_{0};
  double target_turn_max_pose_age_s_ = 0.2;
  bool target_turn_reject_stale_pose_ = true;
  bool flight_packet_input_enabled_ = false;
  std::string flight_packet_topic_ = "/ball/flight_packet";
  double post_net_commit_delay_s_ = 0.05;
  double post_net_future_bounce_tangential_gain_ = 0.348260;
  double post_net_future_bounce_restitution_v_ = 0.916598;
  bool question_fixture_enabled_ = false;
  double question_fixture_max_position_error_m_ = 0.03;
  double question_fixture_max_velocity_error_mps_ = 0.10;
  double question_fixture_max_tts_error_s_ = 0.03;

  double swing_side_split_y_ = -0.25;
  double swing_side_hysteresis_y_ = 0.04;
  std::vector<double> swing_side_fh_y_range_;
  std::vector<double> swing_side_bh_y_range_;
  std::atomic<double> runner_home_y_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<double> runner_home_x_{std::numeric_limits<double>::quiet_NaN()};
  std::vector<double> x_hit_home_support_range_;
  std::string swing_side_reference_mode_ = "live_base_v1";
  // An explicit pre-flight session-boundary freeze owns HOME when requested;
  // otherwise the first valid solve does. Process-start base packets can
  // precede reset/placement and are never HOME by themselves. Side,
  // support-intent and target-tuple classifiers share this exact reference.
  SessionHomeReference session_home_reference_;  // guarded by base_mutex_
  std::atomic<double> last_swing_side_reference_y_{
      std::numeric_limits<double>::quiet_NaN()};
  double last_swing_sign_ = 0.0;
  double target_land_y_fh_ = std::numeric_limits<double>::quiet_NaN();
  double target_land_y_bh_ = std::numeric_limits<double>::quiet_NaN();
  double delta_t_flight_fh_ = std::numeric_limits<double>::quiet_NaN();
  double delta_t_flight_bh_ = std::numeric_limits<double>::quiet_NaN();

  bool publish_flat_command_ = true;
  int racket_flat_schema_ = 2;
  ReachPermissionConfig reach_permission_config_;
  std::uint64_t reach_permission_flight_id_ = 0;
  ReachPermission reach_permission_latched_;
  ReachPermission reach_permission_geometry_latched_;
  bool publish_base_flat_ = false;
  bool publish_serve_ball_flat_ = true;
  std::vector<double> marker_to_base_xyz_{0.0, 0.0, 0.0};
  bool spin_shadow_enabled_ = false;
  SpinPhysicsMode spin_shadow_mode_ =
      SpinPhysicsMode::kVenueGripBounceAndMagnus;
  std::string spin_shadow_mode_name_ = "venue_grip_magnus";

  std::atomic<std::uint64_t> received_samples_{0};
  std::atomic<std::uint64_t> present_samples_{0};
  std::atomic<std::uint64_t> missing_samples_{0};
  std::atomic<std::uint64_t> ring_drops_{0};
  std::atomic<std::uint64_t> out_of_order_samples_{0};
  std::atomic<std::uint64_t> solver_input_samples_{0};
  std::atomic<std::uint64_t> solver_coalesced_samples_{0};
  std::atomic<std::uint64_t> maximum_solver_batch_samples_{0};
  std::atomic<std::uint64_t> trajectory_epoch_{0};
  std::atomic<int> incoming_phase_{
      static_cast<int>(IncomingPhase::kSeekIncoming)};
  std::atomic<std::uint64_t> trajectory_source_resets_{0};
  std::atomic<std::uint64_t> flight_packets_received_{0};
  std::atomic<std::uint64_t> flight_packets_accepted_{0};
  std::atomic<std::uint64_t> flight_packets_duplicate_{0};
  std::atomic<std::uint64_t> flight_packets_conflict_{0};
  std::atomic<std::uint64_t> flight_packets_invalid_{0};
  std::atomic<std::uint64_t> solve_count_{0};
  std::atomic<std::uint64_t> valid_count_{0};
  std::atomic<std::uint64_t> spin_valid_count_{0};
  std::atomic<std::uint64_t> spin_shadow_valid_count_{0};
  std::atomic<std::uint64_t> solver_deadline_miss_count_{0};
  std::atomic<std::uint64_t> sample_sequence_{0};
  std::atomic<std::int64_t> last_accepted_source_stamp_ns_{0};
  std::atomic<std::int64_t> last_source_age_at_callback_ns_{0};
  std::atomic<std::int64_t> last_ball_receipt_steady_ns_{0};
  std::atomic<std::int64_t> maximum_ball_gap_ns_{0};
  std::uint64_t health_previous_received_ = 0;
  std::uint64_t health_previous_solves_ = 0;
  std::int64_t health_previous_steady_ns_ = 0;
};

}  // namespace hope_planner_cpp
