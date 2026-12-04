// Issue #141: GNSS の fix から初期位置を自動で決める。宣言は localization_node.hpp。
//
// 探索そのものは置いた初期位置のまわりの探索（initial_pose_search.cpp、別スレッドで走る）で、このファイルは
// 「いつ始めるか」「答えをどう使うか」「失敗したらどうするか」だけを持つ。
//  - 対象は RTK の Fix・Float だけ（gnss_auto_init_min_status）。単独測位では決めず、初期位置を待つ。
//  - fix の位置（アンテナ）を「置いた位置」、yaw 無しとして探索に渡す（半径 initial_pose_search_radius_m・向きは全周）。
//    あわせて status ごとのアンカー半径（Fix: レバーアーム + gnss_auto_init_fix_anchor_margin_m、Float: gnss_auto_init_float_anchor_radius_m）
//    を渡す。半径の内側の当たりは「置いた姿勢と同じ」、外側は move_fit_margin を超えて上回ったときだけ採用する（決定 (a')）。
//  - 当たりが決まれば、その姿勢で始める。決まらなかったら何も置かず、gnss_auto_init_retry_interval_s を空けて、
//    次の RTK の fix で試す。以前のように失敗のたびに yaw 合わせをやり直して executor を止めることはしない。
//  - ビューアで置いた姿勢（~/set_initial_pose）が先。置かれている間は始めず、探索の途中で置かれたら探索は取り消す。

#include <chrono>
#include <string>

#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>

#include "lightnav_localization/localization_node.hpp"
#include "lightnav_localization/text_format.hpp"

namespace lightnav_localization {
namespace {

// 決まった・決まらなかったの文を last_error に出しておく時間（置いた姿勢のまわりの探索のメモと同じ）。
constexpr double kGnssAutoInitNoteHoldSec = 30.0;
constexpr int kGnssAutoInitFloatStatus = static_cast<int>(GpsFixStatus::kSbasFix);

const char* rtk_fix_name(int status) { return status > kGnssAutoInitFloatStatus ? "Fix" : "Float"; }

std::chrono::steady_clock::duration to_steady_duration(double seconds) {
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

}  // namespace

double LocalizationNode::gnss_auto_init_anchor_radius_m(int fix_status) const {
  if (fix_status <= kGnssAutoInitFloatStatus) return gnss_auto_init_float_anchor_radius_m_;
  // base の位置は、アンテナ（fix）からレバーアームの水平の長さの範囲のどこか（yaw は未知）。それに fix 自体の誤差の余裕を足す。
  return gps_antenna_in_base_.head<2>().norm() + gnss_auto_init_fix_anchor_margin_m_;
}

void LocalizationNode::maybe_start_gnss_auto_initialization(const GpsFix& fix) {
  if (!is_gnss_auto_init_enabled_ || is_mapping() || is_localizer_initialized_) return;
  // 置かれた姿勢（ビューア）か、走っている探索が先。失敗した探索は置いた位置を消すので、ここへ戻って次を試せる。
  if (initial_position_) return;
  // 単独測位（0）以下では決めない。初期位置を待つ。
  if (static_cast<int>(fix.status) < gnss_auto_init_min_status_) return;
  if (!accepts_reported_std_for_start(fix) || !is_usable_initial_fix(fix)) return;
  if (std::chrono::steady_clock::now() < gnss_auto_init_next_attempt_) return;
  // 新しいスキャンが無い間は始めない（スキャンを待つだけで試しの回数と上限を使わない）。次の fix で見直す。
  if (!has_fresh_evaluation_scan()) return;

  initial_position_ = gps_converter_->to_enu(fix);
  initial_yaw_.reset();
  initial_position_from_gps_ = false;
  initial_position_from_service_ = false;
  alignment_target_.reset();
  node_error_.clear();
  gnss_auto_init_fix_status_ = static_cast<int>(fix.status);
  gnss_auto_init_anchor_radius_m_ = gnss_auto_init_anchor_radius_m(gnss_auto_init_fix_status_);
  ++gnss_auto_init_attempt_count_;
  is_initial_pose_search_from_gnss_ = true;
  RCLCPP_INFO(get_logger(),
              "GNSS auto initial pose: RTK %s fix; searching around the antenna position (%.2f, %.2f), radius %.1f m, whole circle of yaw, anchor radius %.2f m (attempt %zu)",
              rtk_fix_name(gnss_auto_init_fix_status_), initial_position_->x(), initial_position_->y(),
              initial_pose_search_parameters_.radius_m, gnss_auto_init_anchor_radius_m_, gnss_auto_init_attempt_count_);
  begin_initial_pose_search();
}

void LocalizationNode::finish_gnss_auto_initialization(const InitialPoseSearchResult& result) {
  const char* fix_name = rtk_fix_name(gnss_auto_init_fix_status_);
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  gnss_auto_init_note_until_ = now + to_steady_duration(kGnssAutoInitNoteHoldSec);
  const std::string effort = std::to_string(result.coarse_pose_count) + " coarse and " + std::to_string(result.refined_pose_count) +
                             " refined poses in " + format_fixed(result.elapsed_sec, 2) + " s";

  if (result.is_found() && initial_position_) {
    // 答えは、アンカー半径の内側の当たりのうち fit が最大の姿勢。外側の当たりは、それを margin を超えて上回ったときだけ。
    const std::string carried_text = adopt_found_initial_pose(result);
    initial_pose_source_ = "gnss";
    gnss_auto_init_outcome_ = GnssAutoInitOutcome::kDecided;
    gnss_auto_init_moved_m_ = result.moved_m;
    is_gnss_auto_init_answer_within_anchor_ = result.is_answer_within_anchor;
    const std::string anchor_text =
        result.is_answer_within_anchor
            ? ", within the anchor radius " + format_fixed(gnss_auto_init_anchor_radius_m_, 2) + " m (the fix was right)"
            : ", outside the anchor radius " + format_fixed(gnss_auto_init_anchor_radius_m_, 2) + " m (" + result.message + "; best fit within the radius " +
                  format_fixed(result.placed_fit_score, 3) + ", margin " + format_fixed(initial_pose_search_parameters_.move_fit_margin, 2) + ")";
    gnss_auto_init_note_ = std::string("GNSS auto initial pose: decided from the RTK ") + fix_name + " fix; hit (inlier ratio " +
                           format_fixed(result.inlier_ratio, 2) + ", criterion " +
                           format_fixed(effective_initial_pose_search_inlier_ratio_min(), 2) + ", fit " +
                           format_fixed(result.fit_score, 3) + "); moved " + format_fixed(result.moved_m, 1) +
                           " m from the antenna position" + anchor_text;
    RCLCPP_INFO(get_logger(), "%s; %s%s", gnss_auto_init_note_.c_str(), effort.c_str(), carried_text.c_str());
    return;
  }

  // 決まらなかった: 何も置かず、間隔を空けて次の RTK の fix で試す。yaw 合わせへは落とさない。
  initial_position_.reset();
  initial_yaw_.reset();
  gnss_auto_init_outcome_ = GnssAutoInitOutcome::kFailed;
  gnss_auto_init_next_attempt_ = now + to_steady_duration(gnss_auto_init_retry_interval_sec_);
  gnss_auto_init_note_ = std::string("GNSS auto initial pose: not decided from the RTK ") + fix_name + " fix (" +
                         describe_initial_pose_search_failure(result) + "); trying again at the first RTK fix after " +
                         format_fixed(gnss_auto_init_retry_interval_sec_, 0) + " s";
  RCLCPP_WARN(get_logger(), "%s; %s", gnss_auto_init_note_.c_str(), effort.c_str());
}

void LocalizationNode::reset_gnss_auto_initialization() {
  is_initial_pose_search_from_gnss_ = false;
  gnss_auto_init_fix_status_ = -1;
  gnss_auto_init_anchor_radius_m_ = 0.0;
  is_gnss_auto_init_answer_within_anchor_ = false;
  gnss_auto_init_attempt_count_ = 0;
  gnss_auto_init_outcome_ = GnssAutoInitOutcome::kNone;
  gnss_auto_init_moved_m_ = 0.0;
  gnss_auto_init_next_attempt_ = std::chrono::steady_clock::time_point();
  gnss_auto_init_note_.clear();
  gnss_auto_init_note_until_ = std::chrono::steady_clock::time_point();
  initial_pose_source_.clear();
}

std::string LocalizationNode::describe_gnss_auto_initialization_state() const {
  if (!is_gnss_auto_init_enabled_) return "disabled";
  if (is_initial_pose_search_from_gnss_) return "searching";
  if (initial_pose_source_ == "gnss") return "decided";
  if (initial_position_ || is_localizer_initialized_) return "not_needed";  // ビューアが置いた姿勢が先
  if (gnss_auto_init_outcome_ == GnssAutoInitOutcome::kFailed && std::chrono::steady_clock::now() < gnss_auto_init_next_attempt_) {
    return "retry_wait";
  }
  return "waiting_for_rtk_fix";
}

void LocalizationNode::add_gnss_auto_init_status_values(diagnostic_msgs::msg::DiagnosticStatus& status) const {
  const auto add = [&status](const std::string& key, const std::string& value) {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = key;
    entry.value = value;
    status.values.push_back(entry);
  };
  add("gnss_auto_init_enabled", is_gnss_auto_init_enabled_ ? "true" : "false");
  add("gnss_auto_init_state", describe_gnss_auto_initialization_state());
  add("gnss_auto_init_attempts", std::to_string(gnss_auto_init_attempt_count_));
  add("initial_pose_source", initial_pose_source_);
  if (gnss_auto_init_attempt_count_ > 0) {
    add("gnss_auto_init_fix", rtk_fix_name(gnss_auto_init_fix_status_));
    add("gnss_auto_init_anchor_radius_m", format_fixed(gnss_auto_init_anchor_radius_m_, 2));
  }
  if (gnss_auto_init_outcome_ == GnssAutoInitOutcome::kDecided) {
    add("gnss_auto_init_moved_m", format_fixed(gnss_auto_init_moved_m_, 3));
    add("gnss_auto_init_within_anchor", is_gnss_auto_init_answer_within_anchor_ ? "true" : "false");
  }
  if (gnss_auto_init_outcome_ == GnssAutoInitOutcome::kFailed) {
    const double seconds_to_retry =
        std::chrono::duration<double>(gnss_auto_init_next_attempt_ - std::chrono::steady_clock::now()).count();
    add("gnss_auto_init_next_try_in_s", format_fixed(seconds_to_retry > 0.0 ? seconds_to_retry : 0.0, 1));
  }
}

}  // namespace lightnav_localization
