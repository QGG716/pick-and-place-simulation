// JSON C entry of the in-process lane's numeric parts that must keep the Python reference's
// floating-point rules (compiled into libm710_kernels with -ffp-contract=off and no builtin
// sin/cos/pow): loaded_merge.h for slice DETACH_TRANSFER. Used by the worker (sc_lane.h, which may not
// include these headers itself: its translation unit has other flags) and by the bitwise checks
// (tools/check_loaded_merge_native.py). Request and reply are JSON text; the reply is malloc'ed and
// freed with m710_lane_free.
#include <cstdlib>
#include <cstring>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "loaded_merge.h"

namespace {
using J = nlohmann::json;
using namespace m710;

struct ModelStore {
  std::vector<FkJoint> joints;
  std::vector<double> base, world, tool;
  lm::Model model;
};

void loadModel(const J& req, ModelStore& st) {
  const J& c = req.at("chain");
  st.base = c.at("base").get<std::vector<double>>();
  st.world = c.at("world").get<std::vector<double>>();
  st.tool = c.at("tool").get<std::vector<double>>();
  const auto origins = c.at("origins").get<std::vector<double>>();
  const auto qi = c.at("q_index").get<std::vector<long>>();
  const auto axes = c.at("axes").get<std::vector<double>>();
  const auto types = c.at("types").get<std::vector<int>>();
  const auto link6 = c.at("link6").get<std::vector<int>>();
  st.joints.resize(qi.size());
  for (size_t j = 0; j < qi.size(); ++j) {
    for (int k = 0; k < 16; ++k) st.joints[j].origin[k] = origins[16 * j + k];
    for (int k = 0; k < 3; ++k) st.joints[j].axis[k] = axes[3 * j + k];
    st.joints[j].q_index = qi[j]; st.joints[j].type = types[j]; st.joints[j].link6 = link6[j] != 0;
  }
  st.model.tcp.base = st.base.data(); st.model.tcp.joints = st.joints.data(); st.model.tcp.joint_count = st.joints.size();
  st.model.tcp.world = st.world.data(); st.model.tcp.tool = st.tool.data();
  const J& p = req.value("posture", J());
  if (p.is_object()) {
    st.model.posture_base = p.at("base").get<std::vector<double>>();
    st.model.posture_origins = p.at("origins").get<std::vector<double>>();
    st.model.posture_axes = p.at("axes").get<std::vector<double>>();
    if (st.model.posture_base.size() != 16 || st.model.posture_origins.size() != 96 || st.model.posture_axes.size() != 18)
      throw std::runtime_error("POSTURE_CHAIN_NOT_SIX_JOINTS");
    st.model.has_posture = true;
  }
}

lm::Rows rows(const J& v) {
  lm::Rows out;
  for (const auto& r : v) {
    lm::Vec6 x;
    for (int j = 0; j < 6; ++j) x[j] = r.at(j).get<double>();
    out.push_back(x);
  }
  return out;
}
lm::Vec6 vec6(const J& v) {
  lm::Vec6 x;
  for (int j = 0; j < 6; ++j) x[j] = v.at(j).get<double>();
  return x;
}
J rowsJson(const lm::Rows& r) {
  J o = J::array();
  for (const auto& x : r) o.push_back(std::vector<double>(x.begin(), x.end()));
  return o;
}
J pathJson(const lm::Path& p) {
  return {{"samples", rowsJson(p.samples)}, {"split", p.split}, {"turn_end", p.turn_end}, {"back_m", p.back_m},
          {"straight_m", p.straight_m}, {"pull_m", p.pull_m}, {"line_start", {p.line_start[0], p.line_start[1], p.line_start[2]}},
          {"line_axis", {p.line_axis[0], p.line_axis[1], p.line_axis[2]}}, {"joint_turn_rad", p.joint_turn_rad},
          {"corner_offset_deg", p.corner_offset_deg}, {"turn_angle_deg", p.turn_angle_deg}};
}
J knotsJson(const std::vector<lm::Knot>& k, double offset = 0., size_t from = 0) {
  J o = J::array();
  for (size_t i = from; i < k.size(); ++i)
    o.push_back({{"t", offset == 0. ? k[i].t : k[i].t + offset}, {"q", std::vector<double>(k[i].q.begin(), k[i].q.end())},
                 {"v", std::vector<double>(k[i].v.begin(), k[i].v.end())}, {"a", std::vector<double>(k[i].a.begin(), k[i].a.end())}});
  return o;
}
// loaded_merge.retime's info dict (without 'index')
J retimeInfo(const lm::Retimed& r, const J& cartesian) {
  J tries = J::array();
  for (const auto& t : r.tries)
    tries.push_back({{"velocity_fraction", t[0]}, {"acceleration_fraction", t[1]}, {"duration_s", t[2]},
                     {"interpolated_peak_velocity_ratio", t[3]}, {"interpolated_peak_acceleration_ratio", t[4]}});
  return {{"duration_s", r.timed.duration_s}, {"split_knot", r.timed.split_knot}, {"split_time_s", r.timed.split_time_s},
          {"speed_at_turn_rad_s", r.timed.speed_at_turn}, {"knots", r.timed.points.size()},
          {"method", "PATH_TOPP_JOINT_ARC_LENGTH_CARTESIAN_LIMITS_ON_STRAIGHT_PART"}, {"grid_points", r.grid_points},
          {"joint_limit_fraction", r.fraction}, {"velocity_fraction", r.velocity_fraction},
          {"acceleration_fraction", r.acceleration_fraction}, {"fraction_tries", tries}, {"cartesian_limits", cartesian},
          {"straight_knot_max_line_deviation_m", r.has_deviation ? J(r.deviation) : J()}, {"joint_path_length_rad", r.length}};
}

J run(const J& req) {
  ModelStore st;
  loadModel(req, st);
  const std::string op = req.at("op");
  const lm::Rows W = rows(req.at("waypoints"));
  const lm::Vec6 qR = vec6(req.at("q_release"));
  const double step = req.at("step").get<double>();
  const auto vel = req.at("velocity").get<std::vector<double>>();
  const auto acc = req.at("acceleration").get<std::vector<double>>();
  const J& cart = req.at("cartesian");
  const double vc = cart.at("velocity_m_s").get<double>(), ac = cart.at("acceleration_m_s2").get<double>(),
               wc = cart.at("rotation_rad_s").get<double>();
  const double fraction = req.at("fraction").get<double>();
  const bool posture = st.model.has_posture;
  try {
    if (op == "blended_path" || op == "retime_blended") {
      const lm::Path path = lm::blendedPath(st.model, W, qR, req.at("back_m").get<double>(), req.at("straight_min_m").get<double>(), step);
      J out = {{"status", "OK"}, {"path", pathJson(path)}};
      if (op == "retime_blended") {
        const lm::Retimed r = lm::retime(st.model, path, posture, vel.data(), acc.data(), vc, ac, wc, fraction);
        out["knots"] = knotsJson(r.timed.points);
        out["timing"] = retimeInfo(r, cart);
      }
      return out;
    }
    if (op == "joined_at_rest") {
      const lm::Retimed a = lm::retime(st.model, lm::straightPath(st.model, W, step), posture, vel.data(), acc.data(), vc, ac, wc, fraction);
      const lm::Vec6 qe = a.timed.points.back().q;
      const lm::Retimed b = lm::retime(st.model, lm::linePath(qe, qR, step), false, vel.data(), acc.data(), vc, ac, wc, fraction);
      const double offset = a.timed.points.back().t;
      J knots = knotsJson(a.timed.points);
      for (auto& k : knotsJson(b.timed.points, offset, 1)) knots.push_back(k);
      const double duration = knots.back().at("t").get<double>();
      J info = {{"method", "STRAIGHT_DETACH_THEN_JOINT_LINE_EACH_PATH_TOPP_JOINED_AT_REST"}, {"knots", knots.size()},
                {"duration_s", duration}, {"split_knot", a.timed.points.size() - 1}, {"split_time_s", offset},
                {"speed_at_turn_rad_s", 0.}, {"detach_timing", retimeInfo(a, cart)}, {"transfer_timing", retimeInfo(b, cart)}};
      return {{"status", "OK"}, {"knots", knots}, {"timing", info}};
    }
    throw std::runtime_error("LANE_JSON_UNKNOWN_OP:" + op);
  } catch (const lm::Unavailable& u) {
    if (u.reason == "RETIME_DELEGATED_TO_PYTHON") return {{"status", "DELEGATED"}, {"reason", u.reason}};
    if (u.reason.rfind("ERROR:", 0) == 0) return {{"status", "ERROR"}, {"reason", u.reason.substr(6)}};
    return {{"status", "UNAVAILABLE"}, {"reason", u.reason}};
  }
}
}  // namespace

extern "C" {
char* m710_lane_json(const char* request) {
  std::string text;
  try {
    text = run(J::parse(request)).dump();
  } catch (const std::exception& e) {
    text = J({{"status", "ERROR"}, {"reason", std::string("LANE_JSON_FAILED:") + e.what()}}).dump();
  }
  char* out = static_cast<char*>(std::malloc(text.size() + 1));
  if (out) std::memcpy(out, text.c_str(), text.size() + 1);
  return out;
}
void m710_lane_free(char* p) { std::free(p); }
}
