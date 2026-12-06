#pragma once
// In-process candidate lane, slice SEGMENT (round 2, task 2026-12-05 section 4 step 1; user
// decision 2026-12-06 "直接做整条车道"): sc_plan_segment runs, inside one worker request, the
// native part of SinglePlanner.plan_segment for one segment:
//   Pilz (the LIN ladder request, or PTP) -> for a failed PTP the OMPL fallback (same request
//   changes, NOT_STARTED_WHEN_SHORT rule) -> rejection / deferral checks -> for a LIN the PATH_TOPP
//   retime (lin_retime.h through libm710_kernels, bitwise equal to lin_retiming.retime) -> the
//   send-grid preparation with the SEND_SLOWDOWN_STEPS search (native_prepare.h, the header
//   libm710_prepare is built from) -> for a LIN still over the limits, the re-plans at lower
//   velocity scales.
// Python builds the plan request with its own functions (context, plan_request, scene handle)
// and, from this reply, writes every sub-call record, raises every exception and runs every
// remaining check exactly as plan_segment does (planner.py native_plan_segment). Sub-calls go
// through the worker's dispatch() as if Python had sent them, with the budget fields of
// SinglePlanner.deadline_native_call computed at dispatch time, and are appended to the
// attempt journal before and after they run.
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
#include "native_prepare.h"
#include "sc_composite.h"

extern "C" int m710_lin_retime(const double* base, size_t joint_count, const double* origins, const long* q_index,
                               const double* axes, const int* types, const int* link6, const double* world, const double* tool,
                               const double* waypoints, size_t count, const double* velocity, const double* acceleration,
                               const double* cartesian, double fraction, size_t grid_points, size_t capacity, double* t, double* q,
                               double* v, double* a, double* scalars, char* error, size_t error_size);

extern "C" char* m710_lane_json(const char* request);
extern "C" void m710_lane_free(char* p);

namespace m710 {

class LaneSegmentRunner : public CompositeRunner {
 public:
  using J = nlohmann::json;
  using Clock = std::chrono::steady_clock;
  using CompositeRunner::CompositeRunner;
  J subs = J::array();

  // SinglePlanner.deadline_native_call's budget fields at dispatch time; records whether the
  // deadline capped the solver budget and whether the reply is a deadline outcome
  // (SinglePlanner.deadline_outcome, evaluated at reply time).
  J subCall(J sub, const std::string& name, double timeout) {
    if (own && own->expired()) throw Stop{own->cancelled() ? "CANCELLED" : "PLANNING_BUDGET_EXHAUSTED"};
    bool capped = false;
    const J& d = request.value("deadline", J());
    double deadline = 0., reserve = 0.;
    if (d.is_null()) {
      sub["request_budget_s"] = timeout - 10.;
    } else {
      deadline = d.at("deadline_monotonic_s").get<double>();
      reserve = d.at("reply_reserve_s").get<double>();
      double left = deadline - reserve - nowS();
      if (sub.contains("allowed_planning_time_s") && left < sub.at("allowed_planning_time_s").get<double>()) {
        capped = true;
        sub["allowed_planning_time_s"] = std::max(left, 1e-3);
      }
      left = deadline - reserve - nowS();
      if (left <= 0) throw Stop{"PLANNING_BUDGET_EXHAUSTED_BEFORE_DISPATCH"};
      sub["request_budget_s"] = std::min(timeout - 10., left);
      sub["absolute_deadline_monotonic_s"] = deadline - reserve;
      sub["deadline_clock_reference_monotonic_s"] = d.at("reference_monotonic_s");
    }
    const size_t index = sequence++;
    const auto t = Clock::now();
    const double started = nowS();
    log({{"event", "START"}, {"index", index}, {"name", name}, {"op", sub.value("op", std::string())}, {"stage", sub.value("stage", J())},
         {"pipeline_id", sub.value("pipeline_id", J())}, {"planner_id", sub.value("planner_id", J())}});
    J result;
    try {
      result = dispatch(sub);
    } catch (const std::exception& e) {
      result = {{"status", "ERROR"}, {"detail", e.what()}};
    }
    restore();
    const double elapsed = std::chrono::duration<double>(Clock::now() - t).count();
    log({{"event", "END"}, {"index", index}, {"name", name}, {"status", result.value("status", J())}, {"elapsed_s", elapsed}});
    bool outcome = false;
    if (!d.is_null()) {
      const std::string text = J({result.value("status", J()), result.value("failure", J()), result.value("path_failure", J()),
                                  result.value("detail", J())}).dump();
      outcome = text.find("NATIVE_ABSOLUTE_DEADLINE_EXPIRED") != std::string::npos ||
                (result.value("status", std::string()) == "NATIVE_SOLVER_BUDGET_EXHAUSTED" && (capped || nowS() >= deadline - reserve - 1e-3));
    }
    subs.push_back({{"index", index}, {"name", name}, {"request", sub}, {"result", result}, {"elapsed_s", elapsed},
                    {"dispatched_monotonic_s", started}, {"solver_budget_from_deadline", capped}, {"deadline_outcome", outcome},
                    {"ipc_timeout_s", d.is_null() ? J(timeout) : J(std::min(timeout, deadline - started + request.value("ipc_grace_s", 0.)))}});
    if (result.value("status", std::string()) == "ERROR") throw Stop{"SUB_REQUEST_ERROR"};
    if (outcome) throw Stop{"DEADLINE_OUTCOME"};
    if (own && own->cancelled()) throw Stop{"CANCELLED"};
    return result;
  }

  // planner.merge_coincident_knots
  static J mergeKnots(const J& points, J& merged) {
    const double dt = 1e-3, dq = 1e-9;
    J out = J::array();
    merged = J::array();
    for (size_t k = 0; k < points.size(); ++k) {
      if (k + 1 < points.size()) {
        const J& p = points[k];
        const J& n = points[k + 1];
        double worst = 0.;
        bool first = true;
        for (size_t j = 0; j < p.at("q").size(); ++j) {
          const double v = std::fabs(p.at("q")[j].get<double>() - n.at("q")[j].get<double>());
          if (first || v > worst) worst = v;
          first = false;
        }
        if (n.at("t").get<double>() - p.at("t").get<double>() < dt && worst <= dq) {
          merged.push_back({{"index", k}, {"t", p.at("t").get<double>()}, {"next_t", n.at("t").get<double>()}});
          continue;
        }
      }
      out.push_back(points[k]);
    }
    return out;
  }

  static std::vector<double> rows6(const J& rows) {
    std::vector<double> out;
    out.reserve(rows.size() * 6);
    for (const auto& r : rows)
      for (const auto& v : r) out.push_back(v.get<double>());
    return out;
  }

  // One prepare() call (native_prepare.prepare's arguments); throws std::runtime_error with the
  // Python error string.
  J prepareOnce(const J& points, double time_scale) {
    const J& p = request.at("prepare");
    PrepareInput in;
    for (const auto& x : points) {
      in.t.push_back(x.at("t").get<double>());
      for (const auto& v : x.at("q")) in.q.push_back(v.get<double>());
      for (const auto& v : x.at("v")) in.v.push_back(v.get<double>());
      for (const auto& v : x.at("a")) in.a.push_back(v.get<double>());
    }
    const J& L = p.at("limits");
    PrepareLimits limits{L.at("lower").get<std::vector<double>>(), L.at("upper").get<std::vector<double>>(),
                         L.at("velocity").get<std::vector<double>>(), L.at("acceleration").get<std::vector<double>>()};
    const bool geometric = p.at("probe_grid").get<std::string>() == "GEOMETRIC";
    const auto out = nativePrepare(in, limits, time_scale, p.at("period_s").get<double>(), p.at("reach_bound_m").get<double>(), geometric);
    auto rows = [](const std::vector<double>& f) {
      J o = J::array();
      for (size_t i = 0; i + 5 < f.size(); i += 6) o.push_back(std::vector<double>(f.begin() + i, f.begin() + i + 6));
      return o;
    };
    J prepared = {{"source_points", points}, {"time_scale", time_scale}, {"t", out.t}, {"q", rows(out.q)}, {"v", rows(out.v)},
                  {"a", rows(out.a)}, {"collision_path", rows(out.collision)}, {"speed_bounds", out.speed_bounds},
                  {"per_interval", out.per_interval},
                  {"scalars", {out.source_duration, out.scaled_duration, out.send_duration, out.terminal_hold, double(out.subdivisions)}}};
    return prepared;
  }

  // prepare_send: controlled.trajectory.slowdown_search(peaks=False) over SEND_SLOWDOWN_STEPS.
  // Returns the prepared arrays with "factor" and "attempts"; throws std::runtime_error with
  // the last error as the Python search raises it.
  J prepareSend(const J& points, double scale) {
    const J& steps = request.at("prepare").at("slowdown_steps");
    J attempts = J::array();
    for (size_t k = 0; k < steps.size(); ++k) {
      const double factor = steps[k].get<double>();
      const bool last = k + 1 == steps.size();
      try {
        J prepared = prepareOnce(points, scale * factor);
        prepared["factor"] = factor;
        prepared["attempts"] = attempts;
        return prepared;
      } catch (const std::runtime_error& e) {
        const std::string what = e.what();
        attempts.push_back({{"factor", factor}, {"result", what}});
        if (last || !(startsWith(what, "INTERPOLATION_LIMIT") || startsWith(what, "DISCRETE_COMMAND_LIMIT"))) throw;
      }
    }
    throw std::runtime_error("PREPARE_NOT_ATTEMPTED");
  }

  struct SegmentError {
    std::string kind, message;
  };

  J retime(const J& points, std::string& reason) {
    const J& r = request.at("retime");
    const J& c = r.at("chain");
    const auto base = c.at("base").get<std::vector<double>>();
    const auto origins = c.at("origins").get<std::vector<double>>();
    const auto qi = c.at("q_index").get<std::vector<long>>();
    const auto axes = c.at("axes").get<std::vector<double>>();
    const auto types = c.at("types").get<std::vector<int>>();
    const auto link6 = c.at("link6").get<std::vector<int>>();
    const auto world = c.at("world").get<std::vector<double>>();
    const auto tool = c.at("tool").get<std::vector<double>>();
    std::vector<double> w;
    for (const auto& p : points)
      for (const auto& v : p.at("q")) w.push_back(v.get<double>());
    const auto vel = r.at("velocity").get<std::vector<double>>();
    const auto acc = r.at("acceleration").get<std::vector<double>>();
    const J& cart = r.at("cartesian");
    const double cartesian[3] = {cart.at("velocity_m_s").get<double>(), cart.at("acceleration_m_s2").get<double>(),
                                 cart.at("rotation_rad_s").get<double>()};
    const size_t cap = 4001;
    std::vector<double> t(cap), q(cap * 6), v(cap * 6), a(cap * 6), scalars(5);
    char error[512] = {0};
    const int status = m710_lin_retime(base.data(), qi.size(), origins.data(), qi.data(), axes.data(), types.data(), link6.data(),
                                       world.data(), tool.data(), w.data(), points.size(), vel.data(), acc.data(), cartesian,
                                       r.at("fraction").get<double>(), 0, cap, t.data(), q.data(), v.data(), a.data(), scalars.data(),
                                       error, sizeof(error));
    if (status) throw std::runtime_error("NATIVE_LIN_RETIME_FAILED:" + std::to_string(status));
    reason = error;
    if (!reason.empty()) return nullptr;
    const size_t k = size_t(scalars[1]);
    J knots = J::array();
    for (size_t i = 0; i < k; ++i)
      knots.push_back({{"t", t[i]}, {"q", std::vector<double>(q.begin() + 6 * i, q.begin() + 6 * i + 6)},
                       {"v", std::vector<double>(v.begin() + 6 * i, v.begin() + 6 * i + 6)},
                       {"a", std::vector<double>(a.begin() + 6 * i, a.begin() + 6 * i + 6)}});
    J info = {{"method", "PATH_TOPP_CUBIC_SPLINE_IN_TCP_DISTANCE"}, {"grid_points", size_t(scalars[0])}, {"knots", k},
              {"duration_s", scalars[2]}, {"path_length_m", scalars[3]}, {"joint_limit_fraction", r.at("fraction")},
              {"cartesian_limits", cart}, {"knot_max_line_deviation_m", scalars[4]}};
    return {{"knots", knots}, {"info", info}};
  }

  static bool accepted(const J& req, const J& result, const std::string& deferred_output) {
    if (result.value("status", std::string()) != "SUCCESS") return false;
    const std::string out = result.value("native_output_status", std::string());
    return out == "PASS" || (req.value("defer_output_check_to_sent_path", false) && out == deferred_output);
  }
  static bool deferralConfirmed(const J& req, const J& result, const std::string& deferred_check) {
    if (req.value("solution_path_check", std::string()) != deferred_check) return true;
    const J& c = result.value("solution_path_check", J());
    return c.is_object() && c.value("mode", std::string()) == deferred_check;
  }

  J run() {
    J out = {{"status", "SEGMENT_DONE"}};
    log({{"event", "LANE_SEGMENT_START"}, {"record", request.value("record", std::string())}});
    J req = request.at("request");
    const std::string record = request.at("record");
    const bool linear = request.at("linear").get<bool>();
    const std::string deferred_output = request.at("deferred_output_status");
    const std::string deferred_check = request.at("deferred_solution_check");
    J events = J::array();
    auto finish = [&](const std::string& outcome) {
      out["outcome"] = outcome;
      out["subs"] = subs;
      out["events"] = events;
      out["final_request_fields"] = {{"pipeline_id", req.value("pipeline_id", J())}, {"planner_id", req.value("planner_id", J())},
                                     {"velocity_scale", req.value("velocity_scale", J())},
                                     {"acceleration_scale", req.value("acceleration_scale", J())},
                                     {"allowed_planning_time_s", req.value("allowed_planning_time_s", J())},
                                     {"solution_path_check", req.contains("solution_path_check") ? req.at("solution_path_check") : J()},
                                     {"has_solution_path_check", req.contains("solution_path_check")}};
      log({{"event", "LANE_SEGMENT_END"}, {"outcome", outcome}, {"sub_requests", subs.size()}});
      out["journal_path"] = journal_path;
      return out;
    };
    try {
      J result;
      const bool ladder = linear && request.value("ladder", false);
      if (linear && !ladder) return finish("UNSUPPORTED_LIN_WITHOUT_LADDER");
      if (ladder) {
        J sub = req;
        sub["lin_retry_scales"] = request.at("lin_retry_scales");
        result = subCall(sub, record + "-pilz-ladder", 120.);
        const J& lr = result.value("lin_retry", J::object());
        if (lr.is_object() && lr.contains("final_velocity_scale")) {
          req["velocity_scale"] = lr.at("final_velocity_scale").get<double>();
          req["acceleration_scale"] = lr.at("final_acceleration_scale").get<double>();
        }
      } else {
        result = subCall(req, record + "-pilz", 120.);
      }
      const std::string status = result.value("status", std::string());
      if (status != "SUCCESS" && !linear && !startsWith(status, "INVALID_START")) {
        const J& o = request.at("ompl");
        req["pipeline_id"] = "ompl";
        req["planner_id"] = o.at("planner_id");
        req["allowed_planning_time_s"] = o.value("allowed_planning_time_s", req.at("allowed_planning_time_s").get<double>());
        if (req.value("solution_path_check", std::string()) == deferred_check) {
          if (o.value("deferred_replacement", J()).is_string()) req["solution_path_check"] = o.at("deferred_replacement");
          else req.erase("solution_path_check");
        }
        const J& d = request.value("deadline", J());
        if (o.value("not_started_when_short", false) && !d.is_null()) {
          const double left = d.at("deadline_monotonic_s").get<double>() - d.at("reply_reserve_s").get<double>() - nowS();
          if (left < req.at("allowed_planning_time_s").get<double>()) {
            out["ompl_not_started"] = {{"remaining_native_s", left}, {"ompl_budget_s", req.at("allowed_planning_time_s")},
                                       {"pilz_status", status}};
            out["result"] = result;
            return finish("OMPL_NOT_STARTED");
          }
        }
        result = subCall(req, record + "-ompl", 120.);
      }
      out["result_after_planning"] = result;
      if (!accepted(req, result, deferred_output)) {
        out["result"] = result;
        return finish("REJECTED");
      }
      if (!deferralConfirmed(req, result, deferred_check)) {
        out["result"] = result;
        out["error"] = "SOLUTION_CHECK_DEFERRAL_NOT_CONFIRMED_BY_WORKER:" + result.value("solution_path_check", J()).dump();
        return finish("DEFERRAL_NOT_CONFIRMED");
      }
      J prepared = nullptr;
      J lin_timing = nullptr;
      if (linear && request.value("retime", J()).is_object()) {
        J merged;
        const J points = mergeKnots(result.at("points"), merged);
        std::string reason;
        J timed = retime(points, reason);
        if (reason == "RETIME_DELEGATED_TO_PYTHON") {
          out["result"] = result;
          return finish("RETIME_DELEGATED_TO_PYTHON");
        }
        if (startsWith(reason, "ERROR:")) {
          out["result"] = result;
          out["error"] = reason.substr(6);
          return finish("RAISE_VALUE_ERROR");
        }
        if (!reason.empty()) {
          lin_timing = {{"fallback", reason.substr(0, 200)}};
          events.push_back({{"event", "RETIME_NOT_USED"}, {"error", reason}});
        } else {
          lin_timing = timed.at("info");
          J m2;
          const J knots = mergeKnots(timed.at("knots"), m2);
          try {
            prepared = prepareSend(knots, request.at("prepare").at("scale").get<double>());
          } catch (const std::runtime_error& e) {
            const std::string what = e.what();
            if (!(startsWith(what, "INTERPOLATION_LIMIT") || startsWith(what, "DISCRETE_COMMAND_LIMIT"))) {
              out["result"] = result;
              out["error"] = what;
              return finish("RAISE_VALUE_ERROR");
            }
            lin_timing["fallback"] = what.substr(0, 200);
            events.push_back({{"event", "RETIME_NOT_USED"}, {"error", what}});
            prepared = nullptr;
          }
        }
      }
      J result_merged = nullptr;
      if (prepared.is_null()) {
        J merged;
        const J points = mergeKnots(result.at("points"), merged);
        if (!merged.empty()) result_merged = merged;
        try {
          prepared = prepareSend(points, request.at("prepare").at("scale").get<double>());
        } catch (const std::runtime_error& e0) {
          std::string error = e0.what();
          if (!linear || !(startsWith(error, "INTERPOLATION_LIMIT") || startsWith(error, "DISCRETE_COMMAND_LIMIT"))) {
            out["result"] = result;
            out["result_coincident_knots_merged"] = result_merged;
            out["error"] = error;
            return finish("RAISE_VALUE_ERROR");
          }
          prepared = nullptr;
          // [f for f in LIN_RETRY_SCALES if f < req['velocity_scale']], taken once before the loop.
          J lower = J::array();
          const double current = req.at("velocity_scale").get<double>();
          for (const auto& entry : request.at("lin_retry_scales_named"))
            if (entry.at(0).get<double>() < current) lower.push_back(entry);
          for (const auto& entry : lower) {
            const double factor = entry.at(0).get<double>();
            req["velocity_scale"] = factor;
            req["acceleration_scale"] = factor;
            events.push_back({{"event", "LIN_LIMIT_REPLAN"}, {"factor", factor}, {"error", error}});
            J retry = subCall(req, record + "-pilz-limit-s" + entry.at(1).get<std::string>(), 120.);
            if (!accepted(req, retry, deferred_output)) continue;
            if (!deferralConfirmed(req, retry, deferred_check)) {
              out["result"] = result;
              out["error"] = "SOLUTION_CHECK_DEFERRAL_NOT_CONFIRMED_BY_WORKER:" + retry.value("solution_path_check", J()).dump();
              return finish("DEFERRAL_NOT_CONFIRMED");
            }
            J m3;
            const J rp = mergeKnots(retry.at("points"), m3);
            try {
              prepared = prepareSend(rp, request.at("prepare").at("scale").get<double>());
            } catch (const std::runtime_error& again) {
              const std::string what = again.what();
              if (!(startsWith(what, "INTERPOLATION_LIMIT") || startsWith(what, "DISCRETE_COMMAND_LIMIT"))) {
                out["result"] = result;
                out["error"] = what;
                return finish("RAISE_VALUE_ERROR");
              }
              error = what;
              continue;
            }
            result = retry;
            result_merged = m3.empty() ? J() : m3;
            out["limit_replan_record"] = record + "-pilz-limit-s" + entry.at(1).get<std::string>();
            break;
          }
          if (prepared.is_null()) {
            out["result"] = result;
            out["error"] = error;
            return finish("RAISE_VALUE_ERROR");
          }
        }
      }
      out["result"] = result;
      out["result_coincident_knots_merged"] = result_merged;
      out["prepared"] = prepared;
      out["lin_timing"] = lin_timing;
      return finish("PREPARED");
    } catch (const Stop& s) {
      out["stopped"] = s.reason;
      return finish("STOPPED");
    }
  }
};

// Slice DETACH_TRANSFER: the native part of SinglePlanner.plan_detach_transfer for one region point -
// for each BLEND_BACK_M value the blended path (loaded_merge.h through libm710_kernels), its turn screen
// (a validate request built from Python's transfer context, as plan_detach_transfer builds it), the
// retime of the first turn that passes; none passing, the at-rest join; then prepare_send. Python
// writes the records, composes the tries rows, the planner record and the segment, and runs every
// check after the preparation exactly as before.
class LaneDetachTransferRunner : public LaneSegmentRunner {
 public:
  using LaneSegmentRunner::LaneSegmentRunner;

  J laneJson(J payload, const std::string& op) {
    payload["op"] = op;
    char* raw = m710_lane_json(payload.dump().c_str());
    if (!raw) throw std::runtime_error("NATIVE_LANE_JSON_FAILED");
    J out = J::parse(raw);
    m710_lane_free(raw);
    return out;
  }

  J run() {
    J out = {{"status", "DETACH_TRANSFER_DONE"}};
    log({{"event", "LANE_DETACH_TRANSFER_START"}, {"record", request.value("record", std::string())}});
    J events = J::array();
    auto finish = [&](const std::string& outcome) {
      out["outcome"] = outcome;
      out["subs"] = subs;
      out["events"] = events;
      out["journal_path"] = journal_path;
      log({{"event", "LANE_DETACH_TRANSFER_END"}, {"outcome", outcome}, {"sub_requests", subs.size()}});
      return out;
    };
    try {
      J geometry = request.at("geometry");
      const J& backs = request.at("blend_back_m");
      const J& names = request.at("turn_records");
      J attempts = J::array();
      J knots = nullptr, timing = nullptr;
      long chosen = -1;
      for (size_t i = 0; i < backs.size(); ++i) {
        J g = geometry;
        g["back_m"] = backs[i];
        J entry = {{"back_m", backs[i]}};
        J bp = laneJson(g, "blended_path");
        const std::string st = bp.value("status", std::string());
        if (st == "DELEGATED") return finish("DELEGATED_TO_PYTHON");
        if (st == "ERROR") { out["error"] = bp.value("reason", std::string()); return finish("RAISE_VALUE_ERROR"); }
        if (st == "UNAVAILABLE") {
          entry["unavailable"] = bp.at("reason");
          attempts.push_back(entry);
          continue;
        }
        const J& path = bp.at("path");
        entry["path"] = {{"straight_m", path.at("straight_m")}, {"pull_m", path.at("pull_m")}, {"joint_turn_rad", path.at("joint_turn_rad")},
                         {"corner_offset_deg", path.at("corner_offset_deg")}, {"turn_angle_deg", path.at("turn_angle_deg")}};
        const long split = path.at("split").get<long>(), turn_end = path.at("turn_end").get<long>();
        J states = J::array();
        for (long k = split; k <= turn_end; ++k) states.push_back(path.at("samples").at(size_t(k)));
        J check = request.at("turn_check");
        check["q_start"] = states.at(0);
        check["probe_path"] = states;
        J result = subCall(check, names.at(i).get<std::string>(), 120.);
        const bool clear = result.value("native_valid", false) && result.value("legacy_intersection_valid", false) &&
                           result.value("path_failure", J()).is_null();
        entry["screen_states"] = states.size();
        entry["screen_index"] = subs.size() - 1;
        entry["clear"] = clear;
        if (!clear) { attempts.push_back(entry); continue; }
        J rt = laneJson(g, "retime_blended");
        const std::string rs = rt.value("status", std::string());
        if (rs == "DELEGATED") return finish("DELEGATED_TO_PYTHON");
        if (rs == "ERROR") { out["error"] = rt.value("reason", std::string()); return finish("RAISE_VALUE_ERROR"); }
        if (rs == "UNAVAILABLE") { entry["retime_unavailable"] = rt.at("reason"); attempts.push_back(entry); continue; }
        attempts.push_back(entry);
        chosen = long(attempts.size()) - 1;
        knots = rt.at("knots");
        timing = rt.at("timing");
        break;
      }
      out["attempts"] = attempts;
      out["chosen"] = chosen;
      if (chosen < 0) {
        J j = laneJson(geometry, "joined_at_rest");
        const std::string js = j.value("status", std::string());
        if (js == "DELEGATED") return finish("DELEGATED_TO_PYTHON");
        if (js == "ERROR") { out["error"] = j.value("reason", std::string()); return finish("RAISE_VALUE_ERROR"); }
        if (js == "UNAVAILABLE") { out["not_timed"] = j.at("reason"); return finish("NOT_TIMED"); }
        knots = j.at("knots");
        timing = j.at("timing");
      }
      out["knots"] = knots;
      out["timing"] = timing;
      try {
        out["prepared"] = prepareSend(knots, request.at("prepare").at("scale").get<double>());
      } catch (const std::runtime_error& e) {
        out["error"] = e.what();
        return finish("RAISE_VALUE_ERROR");
      }
      return finish("PREPARED");
    } catch (const Stop& s) {
      out["stopped"] = s.reason;
      return finish("STOPPED");
    }
  }
};

// Slice REGION_POINT: one release region point's native checks (built by Python with its own functions,
// in the order the sequential screen reaches them) run one after another; the chain stops at the first
// check that does not pass, so nothing is run that the sequential screen would not run. Each item names
// its pass rule: "line" (native_valid, legacy_intersection_valid, no path_failure - joint_line_result) or
// "state" (native_valid and legacy_intersection_valid - the loaded endpoint), and whether a failure ends
// the chain (an endpoint failure under a record-only policy does not).
class LaneValidateChainRunner : public LaneSegmentRunner {
 public:
  using LaneSegmentRunner::LaneSegmentRunner;
  J run() {
    J out = {{"status", "VALIDATE_CHAIN_DONE"}};
    log({{"event", "LANE_VALIDATE_CHAIN_START"}, {"items", request.at("items").size()}});
    J passed = J::array();
    try {
      for (const auto& item : request.at("items")) {
        J result = subCall(item.at("request"), item.at("name").get<std::string>(), 120.);
        const std::string rule = item.at("rule");
        bool ok = result.value("native_valid", false) && result.value("legacy_intersection_valid", false);
        if (rule == "line") ok = ok && result.value("path_failure", J()).is_null();
        passed.push_back(ok);
        if (!ok && item.value("stop_on_failure", true)) break;
      }
      out["outcome"] = "DONE";
    } catch (const Stop& s) {
      out["stopped"] = s.reason;
      out["outcome"] = "STOPPED";
    }
    out["subs"] = subs;
    out["passed"] = passed;
    out["journal_path"] = journal_path;
    log({{"event", "LANE_VALIDATE_CHAIN_END"}, {"sub_requests", subs.size()}});
    return out;
  }
};

}  // namespace m710
