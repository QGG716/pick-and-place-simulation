#pragma once
// What Clearance asks of a prepared pair workspace. Two implementations:
// ClearanceWorkspace (clearance_workspace.h, the reference) and
// CompactWorkspace (compact_workspace.h, request field check_context COMPACT).
#include <moveit/robot_state/robot_state.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace m710 {
class WorkspaceBase {
public:
  struct Stats {
    size_t queries=0, aabb_tests=0, aabb_skips=0, narrow_calls=0, self_narrow=0, world_narrow=0;
    size_t prepared_objects=0, eligible_pairs=0, exempt_pairs=0, hierarchy_nodes_visited=0;
    size_t proxy_constant_cleared=0, proxy_group_cleared=0, proxy_sphere_cleared=0, proxy_unvisited_cleared=0,
           exact_candidates=0, states_with_exact=0;
    double prepare_s=0, geometry_prepare_s=0, pair_filter_s=0, update_s=0, broad_s=0, narrow_s=0, self_s=0, world_s=0;
    const char* pair_cache="OFF";
  } stats;
  std::map<std::string,Stats> phases;
  struct Failure {std::string a,b;double distance=0,limit=0;bool self=false;std::string reason;};
  struct Constraint {double margin;std::vector<double> c;};
  virtual ~WorkspaceBase()=default;
  virtual bool check(const moveit::core::RobotState& state,Failure& failure,const std::string& phase)=0;
  virtual bool adaptive() const=0;
  virtual void perBodyConstraints(bool on)=0;
  virtual bool perBody() const=0;
  virtual double marginCap() const=0;
  virtual void nearPairs(double near_m)=0;
  virtual bool nearPairsOn() const=0;
  virtual double nearPairs() const=0;
  virtual size_t nearPairCount() const=0;
  virtual bool nearPairsHold(moveit::core::RobotState& state,const std::vector<double>& q,double epsilon,size_t& rechecked,double& minimum_lower)=0;
  virtual const std::vector<std::string>& adaptiveJoints() const=0;
  virtual void recording(bool on)=0;
  virtual void adaptiveConstraints(std::vector<Constraint>& out,double& minimum_lower,const std::vector<double>& anchor={})=0;
  virtual unsigned leverOf(const moveit::core::LinkModel* link,double rho,std::vector<double>& lever) const=0;
  virtual bool tightBounds() const=0;
  // True only when every constraint keeps margin - sum_v c_v*|q_v-anchor_v| >= epsilon.
  static bool provenClear(const std::vector<Constraint>& constraints,const std::vector<double>& q,
                          const std::vector<double>& anchor,double epsilon) {
    if(q.size()!=anchor.size())return false;
    for(const auto& c:constraints) {
      if(c.c.size()!=q.size())return false;
      double moved=0.;for(size_t v=0;v<q.size();++v)moved+=c.c[v]*std::abs(q[v]-anchor[v]);
      if(!(c.margin-moved>=epsilon))return false;
    }
    return true;
  }
  static constexpr double kPerBodyBands[4]={.001,.003,.01,.025};
  static void mergeByBand(const std::vector<Constraint>& members,std::vector<Constraint>& out) {
    Constraint band[5];bool used[5]={false,false,false,false,false};
    for(const auto& c:members) {
      int k=0;while(k<4 && c.margin>=kPerBodyBands[k])++k;
      if(!used[k]){band[k]=c;used[k]=true;continue;}
      band[k].margin=std::min(band[k].margin,c.margin);
      for(size_t v=0;v<c.c.size();++v)band[k].c[v]=std::max(band[k].c[v],c.c[v]);
    }
    for(int k=0;k<5;++k)if(used[k])out.push_back(std::move(band[k]));
  }
  // Lever bound of a point set fixed to `link` whose points lie within `rho` of
  // the link frame origin; see ClearanceWorkspace::leverOf.
  static unsigned leverOf(const std::vector<std::string>& joints,const moveit::core::LinkModel* link,double rho,std::vector<double>& lever) {
    lever.assign(joints.size(),0.);unsigned mask=0;double reach=rho;
    for(const auto* l=link;l;l=l->getParentLinkModel()) {
      const auto* j=l->getParentJointModel();if(!j)break;
      const auto type=j->getType();
      if(type!=moveit::core::JointModel::FIXED && type!=moveit::core::JointModel::REVOLUTE && type!=moveit::core::JointModel::PRISMATIC)
        throw std::runtime_error("ADAPTIVE_AUDIT_UNSUPPORTED_JOINT_TYPE");
      const auto it=std::find(joints.begin(),joints.end(),j->getName());
      if(it!=joints.end()) {
        const size_t v=it-joints.begin();mask|=1u<<v;
        lever[v]=type==moveit::core::JointModel::PRISMATIC?1.:reach;
      }
      reach+=l->getJointOriginTransform().translation().norm();
      if(type==moveit::core::JointModel::PRISMATIC) {
        const auto& b=j->getVariableBounds().at(0);
        if(!b.position_bounded_)throw std::runtime_error("ADAPTIVE_AUDIT_UNBOUNDED_PRISMATIC");
        reach+=std::max(std::abs(b.min_position_),std::abs(b.max_position_));
      }
    }
    if(!std::isfinite(reach))throw std::runtime_error("ADAPTIVE_AUDIT_UNBOUNDED_LEVER");
    return mask;
  }
};
}
