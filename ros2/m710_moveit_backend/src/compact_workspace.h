#pragma once
// check_context COMPACT (2026-12-26, user "规划要做到4s以内，该重构的就重构"):
// the pair workspace of a physical single-carton request without the list of
// all its pairs. ClearanceWorkspace (the reference, unchanged) writes out every
// eligible pair (about 780 000), rebuilds every world solid for each request
// and compares every body of a rigid group with every static body near the
// group. Here
//  * the world solids, their bounds, spheres and hierarchy are built once per
//    uploaded scene and shared read-only (StaticWorld);
//  * exemption and limit of a pair come from a table of (moving name) x (name),
//    filled by the same rules: same body name, SRDF matrix, the request's
//    permissions, an attached body's touch links;
//  * near pairs are found body by body in hierarchies (the world's, and one per
//    rigid group in the group's own frame).
// A pair is left out only when a lower bound of its distance exceeds the same
// band; every other pair goes to the same exact FCL query with the same limit,
// in the same order (moving body, then other body). A pair is named by
// a*n+b, which sorts exactly as the reference's pair numbers.
#include <moveit/planning_scene/planning_scene.h>
#include <set>
#include <unordered_map>
#include "clearance_workspace.h"
#include "pair_permissions.h"

namespace m710 {
struct SphereTree {
  struct Node {Eigen::Vector3d lo,hi;int left=-1,right=-1,body=-1;};
  std::vector<Node> nodes;
  // boxes[k] bounds the solid ids[k]; rounding of a frame change is covered by the 1 nm added on every side.
  void build(const std::vector<int>& ids,const std::vector<fcl::AABBd>& boxes) {
    nodes.clear();if(ids.empty())return;nodes.reserve(2*ids.size());
    std::vector<size_t> order(ids.size());std::iota(order.begin(),order.end(),size_t(0));split(order,0,order.size(),ids,boxes);
  }
  // Every id whose box is within `reach` of `center`.
  template<class F> void near(const Eigen::Vector3d& center,double reach,size_t& visited,F&& f) const {
    if(nodes.empty())return;
    int stack[64];int top=0;stack[top++]=0;const double reach2=reach*reach;
    while(top) {
      const Node& n=nodes[stack[--top]];++visited;
      if((n.lo-center).cwiseMax(center-n.hi).cwiseMax(0.).squaredNorm()>reach2)continue;
      if(n.body>=0) {f(n.body);continue;}
      stack[top++]=n.right;stack[top++]=n.left;
    }
  }
private:
  int split(std::vector<size_t>& order,size_t first,size_t last,const std::vector<int>& ids,const std::vector<fcl::AABBd>& boxes) {
    const int index=int(nodes.size());nodes.emplace_back();
    Eigen::Vector3d lo=Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
    for(size_t k=first;k<last;++k) {lo=lo.cwiseMin(boxes[order[k]].min_);hi=hi.cwiseMax(boxes[order[k]].max_);}
    nodes[index].lo=lo.array()-1e-9;nodes[index].hi=hi.array()+1e-9;
    if(last-first==1) {nodes[index].body=ids[order[first]];return index;}
    Eigen::Index axis;(hi-lo).maxCoeff(&axis);const size_t middle=(first+last)/2;   // halving: depth <= 32
    std::nth_element(order.begin()+first,order.begin()+middle,order.begin()+last,[&](size_t a,size_t b) {
      return boxes[a].min_[axis]+boxes[a].max_[axis]<boxes[b].min_[axis]+boxes[b].max_[axis];});
    const int left=split(order,first,middle,ids,boxes),right=split(order,middle,last,ids,boxes);
    nodes[index].left=left;nodes[index].right=right;return index;
  }
};

// The model's robot solids and the SRDF exemptions between them, one per process and model.
class RobotSolids : private collision_detection::CollisionEnvFCL {
public:
  std::unordered_map<std::string,int> link_ids;std::vector<char> exempt;size_t links=0;
  collision_detection::AllowedCollisionMatrix acm;
  explicit RobotSolids(const moveit::core::RobotModelConstPtr& model):CollisionEnvFCL(model),acm(planning_scene::PlanningScene(model).getAllowedCollisionMatrix()) {
    std::vector<std::string> names;for(const auto* l:model->getLinkModelsWithCollisionGeometry()) {link_ids.emplace(l->getName(),int(names.size()));names.push_back(l->getName());}
    links=names.size();exempt.assign(links*links,0);
    for(size_t a=0;a<links;++a)for(size_t b=0;b<links;++b)exempt[a*links+b]=always(names[a],names[b]);
  }
  bool always(const std::string& a,const std::string& b) const {
    collision_detection::AllowedCollision::Type t;return acm.getAllowedCollision(a,b,t)&&t==collision_detection::AllowedCollision::ALWAYS;
  }
  // The SRDF matrix says nothing about this name, so a pair with it is exempt only by the request.
  bool unknownToMatrix(const std::string& name) const {collision_detection::AllowedCollision::Type t;return !acm.hasEntry(name)&&!acm.getDefaultEntry(name,t);}
  bool matrixHasDefaults() const {collision_detection::AllowedCollision::Type t;for(const auto& l:link_ids)if(acm.getDefaultEntry(l.first,t))return true;return false;}
  void objects(const moveit::core::RobotState& state,collision_detection::FCLObject& out) const {constructFCLObjectRobot(state,out);}
  static std::shared_ptr<const RobotSolids> of(const moveit::core::RobotModelConstPtr& model) {
    static std::mutex mutex;static std::map<const void*,std::shared_ptr<const RobotSolids>> cache;
    std::lock_guard<std::mutex> lock(mutex);auto& slot=cache[model.get()];
    if(!slot)slot=std::make_shared<const RobotSolids>(model);
    return slot;
  }
};

// The world solids of one scene; read-only after construction, shared by every request and thread.
class StaticWorld : private collision_detection::CollisionEnvFCL {
public:
  struct Solid {collision_detection::FCLCollisionObjectPtr object;std::string name;int column;fcl::AABBd bounds;Eigen::Vector3d center;double radius;};
  std::vector<Solid> solids;std::vector<std::string> names;std::unordered_map<std::string,int> column_of;SphereTree tree;
  explicit StaticWorld(const planning_scene::PlanningScene& scene)
    : CollisionEnvFCL(scene.getRobotModel(),std::make_shared<collision_detection::World>(*scene.getWorld())) {
    size_t expected=0;
    for(const auto& item:fcl_objs_) {
      const auto shapes=getWorld()->getObject(item.first);
      expected+=shapes->shapes_.size();
      for(const auto& o:item.second.collision_objects_) {
        if(!o || !o->collisionGeometry()) throw std::runtime_error("MISSING_FCL_GEOMETRY");
        const auto* d=static_cast<const collision_detection::CollisionGeometryData*>(o->collisionGeometry()->getUserData());
        if(!d) throw std::runtime_error("MISSING_FCL_METADATA");
        Solid s;s.object=o;s.name=item.first;
        const auto& shape=shapes->shapes_.at(d->shape_index);
        if(shape->type==shapes::MESH)
          s.object=std::make_shared<fcl::CollisionObjectd>(ClearanceWorkspace::buildConvex(static_cast<const shapes::Mesh*>(shape.get())),o->getTransform());
        s.bounds=conservativeWorldBounds(*s.object);
        if(!s.bounds.min_.allFinite()||!s.bounds.max_.allFinite())throw std::runtime_error("UNKNOWN_FCL_AABB");
        const auto sphere=ClearanceWorkspace::localSphere(*s.object);s.center=s.object->getTransform()*sphere.first;s.radius=sphere.second;
        const auto at=column_of.emplace(s.name,int(names.size()));if(at.second)names.push_back(s.name);s.column=at.first->second;
        solids.push_back(std::move(s));
      }
    }
    if(solids.size()!=expected||names.size()!=getWorld()->size()) throw std::runtime_error("MISSING_WORLD_FCL_GEOMETRY");
    std::vector<int> ids(solids.size());std::iota(ids.begin(),ids.end(),0);std::vector<fcl::AABBd> boxes;for(const auto& s:solids)boxes.push_back(s.bounds);
    tree.build(ids,boxes);
  }
};

class CompactWorkspace : public WorkspaceBase {
  using Clock=std::chrono::steady_clock;
  static double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
  using BodyType=collision_detection::BodyType;
  struct Body {
    collision_detection::FCLCollisionObjectPtr object;const moveit::core::LinkModel* link=nullptr;const std::string* name=nullptr;
    BodyType type;size_t shape=0;int row=0,group=0;fcl::AABBd bounds;Eigen::Vector3d local,center;double radius=0.;
  };
  struct Row {std::string name;BodyType type;};
  struct Group {std::vector<int> bodies;SphereTree tree;int reference=-1;Eigen::Isometry3d to_reference;Eigen::Vector3d center_ref=Eigen::Vector3d::Zero(),world;double radius=0.,limit=0.;};
  struct NearPair {int index;double margin;std::vector<double> c,anchor;};
  moveit::core::RobotState context_;
  std::shared_ptr<const RobotSolids> robot_;std::shared_ptr<const StaticWorld> world_;
  collision_detection::FCLObject robot_objects_;std::vector<const moveit::core::AttachedBody*> attached_;
  std::vector<Body> moving_;std::vector<Row> rows_;std::vector<char> exempt_,search_column_;std::vector<double> limit_;double world_limit_=0.,max_limit_=0.;
  std::vector<Group> groups_;std::vector<int> constant_;
  size_t n_=0,width_=0;
  double payload_reserve_=0.,object_reserve_=0.;NativeDeadlinePtr deadline_;
  bool adaptive_=false,per_body_=false,recording_=false;double near_m_=0.;
  static constexpr double kMarginCap=.05;
  std::vector<std::string> joints_;std::vector<unsigned> group_mask_;std::vector<std::vector<double>> group_lever_,body_lever_;
  std::vector<NearPair> near_;std::vector<size_t> body_stamp_;size_t stamp_=0;
  std::unordered_map<int,double> recorded_;

  int column(size_t b) const {return b<moving_.size()?moving_[b].row:int(rows_.size())+world_->solids[b-moving_.size()].column;}
  bool eligible(size_t a,size_t b) const {return !exempt_[size_t(moving_[a].row)*width_+size_t(column(b))];}
  double limitOf(size_t a,size_t b) const {return b<moving_.size()?limit_[size_t(moving_[a].row)*rows_.size()+size_t(moving_[b].row)]:world_limit_;}
  double reserveOf(size_t a,size_t b) const {
    if(moving_[a].type==collision_detection::BodyTypes::ROBOT_ATTACHED||(b<moving_.size()&&moving_[b].type==collision_detection::BodyTypes::ROBOT_ATTACHED))return payload_reserve_;
    return b>=moving_.size()&&!search_column_.empty()&&search_column_[world_->solids[b-moving_.size()].column]?object_reserve_:0.;
  }
  const Eigen::Vector3d& center(size_t i) const {return i<moving_.size()?moving_[i].center:world_->solids[i-moving_.size()].center;}
  double radius(size_t i) const {return i<moving_.size()?moving_[i].radius:world_->solids[i-moving_.size()].radius;}
  const fcl::AABBd& bounds(size_t i) const {return i<moving_.size()?moving_[i].bounds:world_->solids[i-moving_.size()].bounds;}
  const fcl::CollisionObjectd* solid(size_t i) const {return i<moving_.size()?moving_[i].object.get():world_->solids[i-moving_.size()].object.get();}
  const std::string& name(size_t i) const {return i<moving_.size()?*moving_[i].name:world_->solids[i-moving_.size()].name;}
  double sphereGap(size_t a,size_t b) const {return (center(a)-center(b)).norm()-radius(a)-radius(b);}
  int pairId(size_t a,size_t b) const {return int(std::min(a,b)*n_+std::max(a,b));}

  void place(Body& b,const Eigen::Isometry3d& pose) {
    b.object->setTransform(collision_detection::transform2fcl(pose));b.object->computeAABB();b.bounds=conservativeWorldBounds(*b.object);
    b.center=b.object->getTransform()*b.local;
  }
  void placeGroups() {
    for(auto& g:groups_)if(g.reference>=0) {const auto& T=moving_[g.reference].object->getTransform();g.to_reference=T.inverse(Eigen::Isometry);g.world=T*g.center_ref;}
  }
  // Every eligible pair of bodies of two rigid groups whose spheres are within reach + limit; f(a,b,sphere gap), a<b.
  template<class F> void groupPairs(int ga,int gb,double reach,size_t& visited,F&& f) const {
    const Group* A=&groups_[ga];const Group* B=&groups_[gb];
    if(A->bodies.empty()||B->bodies.empty())return;
    if((A->world-B->world).norm()-A->radius-B->radius>reach)return;
    if(A->bodies.size()>B->bodies.size())std::swap(A,B);
    for(int a:A->bodies) {
      const Body& m=moving_[a];
      if((m.center-B->world).norm()-m.radius-B->radius>reach)continue;
      B->tree.near(B->to_reference*m.center,m.radius+reach+1e-9,visited,[&](int b) {
        const size_t i=size_t(std::min(a,b)),j=size_t(std::max(a,b));if(eligible(i,j))f(i,j,sphereGap(i,j));});
    }
  }
  template<class F> void worldPairs(size_t m,double reach,size_t& visited,F&& f) const {
    world_->tree.near(moving_[m].center,moving_[m].radius+reach+1e-9,visited,[&](int s) {
      const size_t b=moving_.size()+size_t(s);if(eligible(m,b))f(m,b,sphereGap(m,b));});
  }
public:
  // required(a,type,b,type): the limit of a pair, Clearance::required; `limit_key` names everything it reads, so
  // its values for the same bodies are kept per process. `permissions`: every pair the request
  // permits besides the SRDF matrix, by name; `removed`: the attached object, no longer in the world.
  CompactWorkspace(const moveit::core::RobotState& state,std::shared_ptr<const StaticWorld> world,
      const std::function<double(const std::string&,BodyType,const std::string&,BodyType)>& required,
      const std::string& limit_key,const PairPermissions& permissions,const std::string& removed,double search_payload_reserve,NativeDeadlinePtr deadline,
      const std::string& adaptive_group,const std::set<std::string>& search_objects={},double search_object_reserve=0.)
    : context_(state),robot_(RobotSolids::of(state.getRobotModel())),world_(std::move(world)),
      payload_reserve_(search_payload_reserve),object_reserve_(search_object_reserve),deadline_(std::move(deadline)) {
    using namespace collision_detection;
    const auto t=Clock::now();
    auto part=std::make_unique<NativeSpan>("compact.robot_solids");
    context_.updateCollisionBodyTransforms();context_.getAttachedBodies(attached_);robot_->objects(context_,robot_objects_);
    std::map<std::pair<std::string,int>,int> row_ids;
    std::map<const moveit::core::LinkModel*,int> group_ids;
    auto group_of=[&](const moveit::core::LinkModel* l)->int {
      while(true) {
        const auto* j=l->getParentJointModel();if(!j)return 0;
        if(j->getType()!=moveit::core::JointModel::FIXED)return group_ids.emplace(l,int(group_ids.size())+1).first->second;
        l=l->getParentLinkModel();if(!l)return 0;
      }
    };
    const moveit::core::LinkModel* last=nullptr;int last_group=0;
    for(const auto& o:robot_objects_.collision_objects_) {
      if(!o || !o->collisionGeometry()) throw std::runtime_error("MISSING_FCL_GEOMETRY");
      const auto* d=static_cast<const CollisionGeometryData*>(o->collisionGeometry()->getUserData());
      if(!d) throw std::runtime_error("MISSING_FCL_METADATA");
      Body b;b.object=o;b.type=d->type;b.shape=d->shape_index;
      const moveit::core::LinkModel* link=nullptr;
      if(b.type==BodyTypes::ROBOT_LINK) {
        b.link=link=d->ptr.link;b.name=&b.link->getName();
        const auto& shape=b.link->getShapes().at(b.shape);
        if(shape->type==shapes::MESH)
          b.object=std::make_shared<fcl::CollisionObjectd>(ClearanceWorkspace::robotConvex(b.link,b.shape,static_cast<const shapes::Mesh*>(shape.get())),o->getTransform());
      } else {
        for(const auto* body:attached_)if(body->getName()==d->getID())b.name=&body->getName();
        if(!b.name)throw std::runtime_error("MISSING_FCL_METADATA");
        link=context_.getAttachedBody(*b.name)->getAttachedLink();
      }
      const auto sphere=ClearanceWorkspace::localSphere(*b.object);b.local=sphere.first;b.radius=sphere.second;
      b.center=b.object->getTransform()*b.local;b.bounds=conservativeWorldBounds(*b.object);
      if(link!=last) {last=link;last_group=group_of(link);}
      b.group=last_group;
      const auto row=row_ids.emplace(std::make_pair(*b.name,int(b.type)),int(rows_.size()));
      if(row.second)rows_.push_back({*b.name,b.type});
      b.row=row.first->second;moving_.push_back(std::move(b));
    }
    size_t expected=0;for(const auto* link:context_.getRobotModel()->getLinkModelsWithCollisionGeometry())expected+=link->getShapes().size();
    for(const auto* body:attached_)expected+=body->getShapes().size();
    if(moving_.size()!=expected) throw std::runtime_error("MISSING_ROBOT_FCL_GEOMETRY");
    n_=moving_.size()+world_->solids.size();width_=rows_.size()+world_->names.size();
    if(moving_.size()*n_>size_t(std::numeric_limits<int>::max()))throw std::runtime_error("COMPACT_WORKSPACE_TOO_LARGE");
    stats.geometry_prepare_s=elapsed(t);const auto filtering=Clock::now();
    part.reset();part=std::make_unique<NativeSpan>("compact.table");
    fillTable(required,limit_key,permissions,removed);
    part.reset();part=std::make_unique<NativeSpan>("compact.groups");
    if(!search_objects.empty()) {
      search_column_.assign(world_->names.size(),0);
      for(const auto& id:search_objects) {const auto at=world_->column_of.find(id);if(at!=world_->column_of.end())search_column_[at->second]=1;}
    }
    groups_.resize(group_ids.size()+1);
    for(size_t i=0;i<moving_.size();++i)groups_[moving_[i].group].bodies.push_back(int(i));
    for(auto& g:groups_) {
      if(g.bodies.empty())continue;
      g.reference=g.bodies.front();g.to_reference=moving_[g.reference].object->getTransform().inverse(Eigen::Isometry);
      std::vector<fcl::AABBd> boxes;boxes.reserve(g.bodies.size());std::vector<Eigen::Vector3d> rel;rel.reserve(g.bodies.size());
      for(int i:g.bodies) {
        const auto& o=*moving_[i].object;const auto& box=o.collisionGeometry()->aabb_local;const Eigen::Isometry3d T=g.to_reference*o.getTransform();
        const Eigen::Vector3d c=T*((box.min_+box.max_)*.5),h=T.linear().cwiseAbs()*((box.max_-box.min_)*.5);
        boxes.emplace_back(Eigen::Vector3d(c-h),Eigen::Vector3d(c+h));rel.push_back(g.to_reference*moving_[i].center);
      }
      g.tree.build(g.bodies,boxes);
      for(const auto& r:rel)g.center_ref+=r;g.center_ref/=double(rel.size());
      for(size_t k=0;k<rel.size();++k)g.radius=std::max(g.radius,(rel[k]-g.center_ref).norm()+moving_[g.bodies[k]].radius);
      g.radius=g.radius*(1.+1e-9)+1e-9;
    }
    placeGroups();
    // Pairs of constant relative pose: within a group, and the static robot links against the world.
    const double widest=max_limit_+std::max(payload_reserve_,object_reserve_)+.001;size_t visited=0;
    auto constant=[&](size_t a,size_t b,double sphere) {
      const double band=limitOf(a,b)+reserveOf(a,b)+.001,aabb=bounds(a).distance(bounds(b));
      if((std::isfinite(aabb)&&aabb>band)||(std::isfinite(sphere)&&sphere>band))return;
      constant_.push_back(pairId(a,b));
    };
    for(const auto& g:groups_)for(int a:g.bodies)g.tree.near(g.to_reference*moving_[a].center,moving_[a].radius+widest+1e-9,visited,[&](int b) {
      if(b>a&&eligible(size_t(a),size_t(b)))constant(size_t(a),size_t(b),sphereGap(size_t(a),size_t(b)));});
    for(int a:groups_[0].bodies)worldPairs(size_t(a),widest,visited,constant);
    part.reset();if(!adaptive_group.empty()) {NativeSpan span("compact.adaptive");prepareAdaptive(adaptive_group);}
    stats.pair_cache="COMPACT";stats.pair_filter_s=elapsed(filtering);stats.prepared_objects=n_;stats.prepare_s=elapsed(t);
  }
private:
  void fillTable(const std::function<double(const std::string&,BodyType,const std::string&,BodyType)>& required,const std::string& limit_key,const PairPermissions& permissions,const std::string& removed) {
    using namespace collision_detection;
    const size_t rows=rows_.size(),world=world_->names.size();
    exempt_.assign(rows*width_,0);
    struct Limits {std::string key;std::vector<std::pair<std::string,int>> rows;std::vector<double> values;};
    static std::mutex limits_mutex;static std::list<std::shared_ptr<const Limits>> limits;
    std::vector<std::pair<std::string,int>> signature;for(const auto& row:rows_)signature.emplace_back(row.name,int(row.type));
    std::shared_ptr<const Limits> kept;
    {std::lock_guard<std::mutex> lock(limits_mutex);for(const auto& l:limits)if(l->key==limit_key&&l->rows==signature)kept=l;}
    if(!kept) {
      auto made=std::make_shared<Limits>();made->key=limit_key;made->rows=signature;made->values.resize(rows*rows);
      for(size_t a=0;a<rows;++a)for(size_t b=0;b<rows;++b)made->values[a*rows+b]=required(rows_[a].name,rows_[a].type,rows_[b].name,rows_[b].type);
      kept=made;std::lock_guard<std::mutex> lock(limits_mutex);limits.push_front(kept);while(limits.size()>16)limits.pop_back();
    }
    limit_=kept->values;
    std::unordered_map<std::string,std::vector<int>> by_name;for(size_t r=0;r<rows;++r)by_name[rows_[r].name].push_back(int(r));
    std::vector<int> link(rows,-1);
    for(size_t r=0;r<rows;++r) {const auto at=robot_->link_ids.find(rows_[r].name);if(at!=robot_->link_ids.end())link[r]=at->second;}
    for(size_t a=0;a<rows;++a)for(size_t b=0;b<rows;++b) {
      const auto& x=rows_[a];const auto& y=rows_[b];
      auto touches=[&](const Row& body,const Row& other) {
        return body.type==BodyTypes::ROBOT_ATTACHED&&other.type==BodyTypes::ROBOT_LINK&&context_.getAttachedBody(body.name)->getTouchLinks().count(other.name)>0;};
      const bool attached=x.type==BodyTypes::ROBOT_ATTACHED||y.type==BodyTypes::ROBOT_ATTACHED;
      const bool matrix=link[a]>=0&&link[b]>=0?bool(robot_->exempt[size_t(link[a])*robot_->links+size_t(link[b])]):robot_->always(x.name,y.name);
      exempt_[a*width_+b]=a==b||matrix||(attached&&(touches(x,y)||touches(y,x)));
    }
    const bool defaults=robot_->matrixHasDefaults();bool first=true;
    for(size_t w=0;w<world;++w) {
      const auto& name=world_->names[w];
      if(defaults||!robot_->unknownToMatrix(name))for(size_t a=0;a<rows;++a)if(robot_->always(rows_[a].name,name))exempt_[a*width_+rows+w]=1;
    }
    for(size_t a=0;a<rows&&world;++a) {
      const double d=required(rows_[a].name,rows_[a].type,world_->names.front(),BodyTypes::WORLD_OBJECT);
      if(!first&&d!=world_limit_)throw std::runtime_error("COMPACT_WORKSPACE_WORLD_LIMIT_NOT_UNIFORM");
      world_limit_=d;first=false;
    }
    auto permit=[&](int row,const std::string& b) {
      const auto at=by_name.find(b);if(at!=by_name.end())for(int r:at->second)exempt_[size_t(row)*width_+size_t(r)]=exempt_[size_t(r)*width_+size_t(row)]=1;
      const auto w=world_->column_of.find(b);if(w!=world_->column_of.end())exempt_[size_t(row)*width_+rows+size_t(w->second)]=1;
    };
    std::vector<std::vector<int>> listed;
    for(const auto& l:permissions.lists) {listed.emplace_back();for(const auto& n:l){const auto at=by_name.find(n);if(at!=by_name.end())listed.back().insert(listed.back().end(),at->second.begin(),at->second.end());}}
    for(const auto& item:permissions.items) {
      if(item.links<0) {
        auto at=by_name.find(item.a);if(at!=by_name.end())for(int r:at->second)permit(r,item.b);
        at=by_name.find(item.b);if(at!=by_name.end())for(int r:at->second)permit(r,item.a);
        continue;
      }
      const auto w=world_->column_of.find(item.a);
      if(w!=world_->column_of.end())for(int r:listed[item.links])exempt_[size_t(r)*width_+rows+size_t(w->second)]=1;
      const auto at=by_name.find(item.a);
      if(at!=by_name.end())for(int r:at->second)for(const auto& l:permissions.lists[item.links])permit(r,l);
    }
    std::vector<size_t> count(width_,0);for(size_t i=0;i<n_;++i)++count[size_t(column(i))];
    size_t skipped=0;
    if(!removed.empty()) {
      const auto w=world_->column_of.find(removed);
      if(w!=world_->column_of.end()) {for(size_t a=0;a<rows;++a)exempt_[a*width_+rows+size_t(w->second)]=1;skipped=count[rows+size_t(w->second)];count[rows+size_t(w->second)]=0;}
    }
    // The reference's evidence counts: pairs (a,b), a<b, a moving.
    for(size_t a=0;a<rows;++a)for(size_t b=0;b<rows;++b)if(!exempt_[a*width_+b])max_limit_=std::max(max_limit_,limit_[a*rows+b]);
    max_limit_=std::max(max_limit_,world_limit_);
    std::vector<size_t> open(rows,0);
    for(size_t a=0;a<rows;++a)for(size_t w=rows;w<width_;++w)if(!exempt_[a*width_+w])open[a]+=count[w];
    for(size_t a=0;a<moving_.size();++a) {
      const size_t r=size_t(moving_[a].row);stats.eligible_pairs+=open[r];
      for(size_t b=a+1;b<moving_.size();++b)stats.eligible_pairs+=!exempt_[r*width_+size_t(moving_[b].row)];
    }
    stats.exempt_pairs=moving_.size()*(moving_.size()-1)/2+moving_.size()*(world_->solids.size()-skipped)-stats.eligible_pairs;
  }
  void prepareAdaptive(const std::string& group_name) {
    const auto* group=context_.getRobotModel()->getJointModelGroup(group_name);
    if(!group)throw std::runtime_error("ADAPTIVE_AUDIT_GROUP_UNKNOWN");
    joints_=group->getVariableNames();
    if(joints_.empty()||joints_.size()>16)throw std::runtime_error("ADAPTIVE_AUDIT_GROUP_SIZE");
    for(const auto& name:joints_) {
      const auto* j=context_.getRobotModel()->getJointOfVariable(name);
      if(!j||j->getVariableCount()!=1||j->getName()!=name||j->getMimic())throw std::runtime_error("ADAPTIVE_AUDIT_UNSUPPORTED_JOINT_TYPE");
    }
    group_mask_.assign(groups_.size(),0u);group_lever_.assign(groups_.size(),std::vector<double>(joints_.size(),0.));body_lever_.resize(moving_.size());
    std::vector<char> seen(groups_.size(),0);
    for(size_t i=0;i<moving_.size();++i) {
      const auto& b=moving_[i];const auto* link=b.link?b.link:context_.getAttachedBody(*b.name)->getAttachedLink();
      const double rho=(context_.getGlobalLinkTransform(link).inverse()*b.center).norm()+b.radius;
      if(!std::isfinite(rho))throw std::runtime_error("ADAPTIVE_AUDIT_UNBOUNDED_BODY");
      std::vector<double> lever;const unsigned mask=leverOf(link,rho,lever);const int g=b.group;
      if(!g) {if(mask)throw std::runtime_error("ADAPTIVE_AUDIT_GROUP_MASK_MISMATCH");continue;}
      if(seen[g]&&group_mask_[g]!=mask)throw std::runtime_error("ADAPTIVE_AUDIT_GROUP_MASK_MISMATCH");
      seen[g]=1;group_mask_[g]=mask;
      for(size_t v=0;v<lever.size();++v)group_lever_[g][v]=std::max(group_lever_[g][v],lever[v]);
      body_lever_[i]=std::move(lever);
    }
    adaptive_=true;
  }
public:
  bool adaptive() const override {return adaptive_;}
  void perBodyConstraints(bool on) override {if(on&&!adaptive_)throw std::runtime_error("ADAPTIVE_AUDIT_NOT_PREPARED");per_body_=on;}
  bool perBody() const override {return per_body_;}
  double marginCap() const override {return kMarginCap;}
  void nearPairs(double near_m) override {
    if(!per_body_)throw std::runtime_error("ADAPTIVE_NEAR_PAIRS_SCOPE_INVALID");
    if(!std::isfinite(near_m)||near_m<.002||near_m>kMarginCap)throw std::runtime_error("ADAPTIVE_NEAR_PAIR_M_INVALID");
    near_m_=near_m;near_.clear();
  }
  bool nearPairsOn() const override {return near_m_>0.;}
  double nearPairs() const override {return near_m_;}
  size_t nearPairCount() const override {return near_.size();}
  const std::vector<std::string>& adaptiveJoints() const override {return joints_;}
  unsigned leverOf(const moveit::core::LinkModel* link,double rho,std::vector<double>& lever) const override {return WorkspaceBase::leverOf(joints_,link,rho,lever);}
  void recording(bool on) override {recording_=on&&adaptive_;}
  bool tightBounds() const override {return true;}
  size_t movingBodies() const {return moving_.size();}
  // Test access: exemption and limit of the pair of two bodies in the reference's body order.
  bool pairEligible(size_t a,size_t b) const {return eligible(a,b);}
  double pairLimit(size_t a,size_t b) const {return limitOf(a,b);}

  // As ClearanceWorkspace::nearPairsHold.
  bool nearPairsHold(moveit::core::RobotState& state,const std::vector<double>& q,double epsilon,size_t& rechecked,double& minimum_lower) override {
    bool current=false;const size_t m=moving_.size();
    for(auto& near:near_) {
      double moved=0.;for(size_t v=0;v<q.size();++v)moved+=near.c[v]*std::abs(q[v]-near.anchor[v]);
      if(near.margin-moved>=epsilon)continue;
      if(!current) {state.updateLinkTransforms();body_stamp_.resize(m,0);++stamp_;current=true;}
      const size_t a=size_t(near.index)/n_,b=size_t(near.index)%n_;
      for(size_t i:{a,b}) {
        if(i>=m||body_stamp_[i]==stamp_)continue;
        auto& body=moving_[i];Eigen::Isometry3d pose;
        if(!body.link)pose=state.getAttachedBody(*body.name)->getGlobalCollisionBodyTransforms().at(body.shape);
        else if(body.link->areCollisionOriginTransformsIdentity()[body.shape])pose=state.getGlobalLinkTransform(body.link);
        else pose=state.getGlobalLinkTransform(body.link)*body.link->getCollisionOriginTransforms()[body.shape];
        if(!pose.matrix().allFinite())return false;
        place(body,pose);if(!body.bounds.min_.allFinite()||!body.bounds.max_.allFinite())return false;
        body_stamp_[i]=stamp_;
      }
      ++rechecked;const double limit=limitOf(a,b);
      double lb=std::max(sphereGap(a,b),bounds(a).distance(bounds(b)));
      if(!std::isfinite(lb))return false;
      if(lb-limit<near_m_) {
        fcl::DistanceResultd result;result.min_distance=limit+kMarginCap+.001;
        const double d=fcl::distance(solid(a),solid(b),fcl::DistanceRequestd(false),result);
        if(!std::isfinite(d)||!std::isfinite(result.min_distance)||d<=0||d+1e-9<limit)return false;
        lb=std::max(lb,d);
      }
      minimum_lower=std::min(minimum_lower,lb);
      near.margin=std::min(kMarginCap,lb-limit);near.anchor=q;
    }
    return true;
  }
  // As ClearanceWorkspace::adaptiveConstraintsPerBody. A pair the hierarchies leave out is farther than
  // its limit + the margin cap, which the group constraint (margin cap, group lever) covers.
  void adaptiveConstraints(std::vector<Constraint>& out,double& minimum_lower,const std::vector<double>& anchor={}) override {
    if(!adaptive_||!per_body_)throw std::runtime_error("ADAPTIVE_AUDIT_NOT_PREPARED");
    near_.clear();if(near_m_>0.&&anchor.size()!=joints_.size())throw std::runtime_error("ADAPTIVE_NEAR_PAIRS_NEED_THE_ANCHOR");
    out.clear();minimum_lower=max_limit_+kMarginCap;const size_t nv=joints_.size();size_t visited=0;const double reach=max_limit_+kMarginCap;
    // nearPairsHold() may have moved single bodies since the last check of this very state; check() placed all of them.
    placeGroups();
    auto lower=[&](size_t a,size_t b,double sphere) {
      double lb=std::max(sphere,bounds(a).distance(bounds(b)));
      const auto at=recorded_.find(pairId(a,b));if(at!=recorded_.end())lb=std::max(lb,at->second);
      if(!std::isfinite(lb))throw std::runtime_error("ADAPTIVE_AUDIT_UNKNOWN_LOWER_BOUND");
      minimum_lower=std::min(minimum_lower,lb);return lb-limitOf(a,b);
    };
    for(int ga=1;ga<int(groups_.size());++ga)for(int gb=ga+1;gb<int(groups_.size());++gb) {
      if(groups_[ga].bodies.empty()||groups_[gb].bodies.empty())continue;
      const unsigned only=group_mask_[ga]^group_mask_[gb];if(!only)continue;
      std::vector<double> c(nv,0.);for(size_t v=0;v<nv;++v)if((only>>v)&1u)c[v]=(group_mask_[ga]>>v)&1u?group_lever_[ga][v]:group_lever_[gb][v];
      out.push_back({kMarginCap,c});std::vector<Constraint> members;
      groupPairs(ga,gb,reach,visited,[&](size_t a,size_t b,double sphere) {
        if(sphere-limitOf(a,b)>=kMarginCap)return;
        const double margin=std::min(kMarginCap,lower(a,b,sphere));if(margin>=kMarginCap)return;
        const unsigned ma=group_mask_[moving_[a].group];std::vector<double> cp(nv,0.);
        for(size_t v=0;v<nv;++v)if((only>>v)&1u)cp[v]=(ma>>v)&1u?body_lever_[a][v]:body_lever_[b][v];
        if(margin<near_m_)near_.push_back({pairId(a,b),margin,std::move(cp),anchor});else members.push_back({margin,std::move(cp)});
      });
      mergeByBand(members,out);
    }
    for(int g=1;g<int(groups_.size());++g) {
      if(!group_mask_[g]||groups_[g].bodies.empty())continue;
      out.push_back({kMarginCap,group_lever_[g]});std::vector<Constraint> members;
      std::vector<double> margin(moving_.size(),kMarginCap);
      auto against=[&](size_t a,size_t b,double sphere) {
        const size_t m=moving_[a].group==g?a:b;
        if(sphere-limitOf(a,b)>=margin[m])return;
        const double one=lower(a,b,sphere);
        if(one<near_m_)near_.push_back({pairId(a,b),one,body_lever_[m],anchor});else margin[m]=std::min(margin[m],one);
      };
      groupPairs(0,g,reach,visited,against);
      for(int m:groups_[g].bodies)worldPairs(size_t(m),reach,visited,against);
      for(int m:groups_[g].bodies)if(margin[m]<kMarginCap)members.push_back({margin[m],body_lever_[m]});
      mergeByBand(members,out);
    }
  }
  // Same decision, first pair and distance as ClearanceWorkspace::check.
  bool check(const moveit::core::RobotState& state,Failure& failure,const std::string& phase) override {
    auto expired=[&](){if(!nativeExpired(deadline_))return false;
      failure.reason="NATIVE_ABSOLUTE_DEADLINE_EXPIRED";failure.distance=std::numeric_limits<double>::quiet_NaN();return true;};
    if(expired())return false;
    auto& s=phases[phase];const Stats before=s;
    struct TimingDelta {
      bool on;const Stats& before;const Stats& after;const std::string& phase;
      ~TimingDelta() {
        if(!on)return;
        NativeTiming::instance().workspace(phase,double(after.hierarchy_nodes_visited-before.hierarchy_nodes_visited),
          double(after.aabb_tests-before.aabb_tests),double(after.aabb_skips-before.aabb_skips),
          double(after.narrow_calls-before.narrow_calls),double(after.self_narrow-before.self_narrow),
          double(after.world_narrow-before.world_narrow),after.update_s-before.update_s,
          after.broad_s-before.broad_s,after.narrow_s-before.narrow_s);
      }
    } timing_delta{NativeTiming::enabled(),before,s,phase};
    ++s.queries;const auto updating=Clock::now();recorded_.clear();
    if(state.getRobotModel()!=context_.getRobotModel()) throw std::runtime_error("WORKSPACE_MODEL_CHANGED");
    std::vector<const moveit::core::AttachedBody*> current;state.getAttachedBodies(current);
    if(current.size()!=attached_.size()) throw std::runtime_error("WORKSPACE_ATTACHMENT_CHANGED");
    for(const auto* expected:attached_) {
      const auto* actual=state.getAttachedBody(expected->getName());
      if(!actual || actual->getAttachedLink()!=expected->getAttachedLink() || actual->getShapes()!=expected->getShapes() ||
         actual->getTouchLinks()!=expected->getTouchLinks()) throw std::runtime_error("WORKSPACE_ATTACHMENT_CHANGED");
      const auto& a=actual->getShapePosesInLinkFrame();const auto& b=expected->getShapePosesInLinkFrame();
      if(a.size()!=b.size()) throw std::runtime_error("WORKSPACE_ATTACHMENT_CHANGED");
      for(size_t i=0;i<a.size();++i) if(a[i].matrix()!=b[i].matrix()) throw std::runtime_error("WORKSPACE_ATTACHMENT_CHANGED");
    }
    for(auto& b:moving_) {
      const auto& transform=b.link?state.getCollisionBodyTransform(b.link,b.shape):state.getAttachedBody(*b.name)->getGlobalCollisionBodyTransforms().at(b.shape);
      if(!transform.matrix().allFinite()) throw std::runtime_error("INVALID_FCL_TRANSFORM");
      place(b,transform);
      if(!b.bounds.min_.allFinite() || !b.bounds.max_.allFinite()) throw std::runtime_error("UNKNOWN_FCL_AABB");
    }
    placeGroups();s.update_s+=elapsed(updating);
    const auto broad=Clock::now();const double narrow_before=s.narrow_s;
    auto finish=[&](){s.broad_s+=elapsed(broad)-(s.narrow_s-narrow_before);};
    const bool search=phase=="search";const double widest=max_limit_+(search?std::max(payload_reserve_,object_reserve_):0.)+.001;
    auto limitNow=[&](size_t a,size_t b){return limitOf(a,b)+(search?reserveOf(a,b):0.);};
    std::vector<int> nearby=constant_;
    auto collect=[&](size_t a,size_t b,double sphere) {
      if(sphere>limitNow(a,b)+.001) {++s.proxy_sphere_cleared;return;}
      nearby.push_back(pairId(a,b));
    };
    for(int ga=0;ga<int(groups_.size());++ga) {
      if(expired()) {finish();return false;}
      for(int gb=ga+1;gb<int(groups_.size());++gb)groupPairs(ga,gb,widest,s.hierarchy_nodes_visited,collect);
      if(ga)for(int m:groups_[ga].bodies)worldPairs(size_t(m),widest,s.hierarchy_nodes_visited,collect);
    }
    std::sort(nearby.begin(),nearby.end());s.exact_candidates+=nearby.size();s.aabb_skips+=stats.eligible_pairs-std::min(stats.eligible_pairs,nearby.size());
    const size_t narrow_at_start=s.narrow_calls;struct ExactCount {Stats& s;size_t start;~ExactCount(){if(s.narrow_calls>start)++s.states_with_exact;}} exact_count{s,narrow_at_start};
    for(int index:nearby) {
      if(expired()) {finish();return false;}
      const size_t a=size_t(index)/n_,b=size_t(index)%n_;const double limit=limitNow(a,b);++s.aabb_tests;
      const double lower=bounds(a).distance(bounds(b));
      if(!std::isfinite(lower)) throw std::runtime_error("UNKNOWN_AABB_DISTANCE");
      if(lower>limit+.001) {++s.aabb_skips;continue;}
      const auto narrow=Clock::now();const bool self=b<moving_.size();++s.narrow_calls;++(self?s.self_narrow:s.world_narrow);
      fcl::DistanceResultd result;result.min_distance=limit+(recording_?kMarginCap:0.)+.001;
      const double d=fcl::distance(solid(a),solid(b),fcl::DistanceRequestd(false),result);
      if(recording_&&std::isfinite(d))recorded_[index]=d;
      const double dt=elapsed(narrow);s.narrow_s+=dt;(self?s.self_s:s.world_s)+=dt;
      if(expired()) {finish();return false;}
      if(!std::isfinite(d) || !std::isfinite(result.min_distance) || d<=0 || d+1e-9<limit) {
        failure={name(a),name(b),d,limit,self};finish();return false;
      }
    }
    finish();return true;
  }
};
}
