#pragma once
// Collision permissions of one request as named pairs and (object x links)
// products, in the order of the pair list they stand for. A single-carton
// request permits about 900 objects x 36 cup solids; as a list of string pairs
// this was built, stored in an ACM and compared several times per request.
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace m710 {
class PairPermissions {
public:
  struct Item {std::string a,b;int links=-1;};   // links>=0: a with every link of lists[links]
  std::vector<Item> items;std::vector<std::vector<std::string>> lists;
  void add(const std::string& a,const std::string& b) {items.push_back({a,b,-1});}
  int list(std::vector<std::string> links) {lists.push_back(std::move(links));return int(lists.size())-1;}
  void addProduct(const std::string& object,int links) {items.push_back({object,std::string(),links});}
  size_t size() const {size_t n=0;for(const auto& i:items)n+=i.links<0?1:lists[i.links].size();return n;}
  template<class F> void each(F&& f) const {
    for(const auto& i:items) {if(i.links<0)f(i.a,i.b);else for(const auto& l:lists[i.links])f(i.a,l);}
  }
  nlohmann::json json() const {auto out=nlohmann::json::array();each([&](const std::string& a,const std::string& b){out.push_back(nlohmann::json::array({a,b}));});return out;}
  // The same list, element by element, as `pairs`.
  bool equals(const nlohmann::json& pairs) const {
    if(!pairs.is_array()||pairs.size()!=size())return false;
    size_t k=0;bool same=true;
    each([&](const std::string& a,const std::string& b) {
      if(!same)return;const auto& p=pairs[k++];
      same=p.is_array()&&p.size()==2&&p[0].is_string()&&p[1].is_string()&&p[0].get_ref<const std::string&>()==a&&p[1].get_ref<const std::string&>()==b;
    });
    return same;
  }
};
// World objects of a request by id. An id that is not a string finds nothing.
class WorldIndex {
  std::unordered_map<std::string,std::vector<const nlohmann::json*>> rows_;std::vector<const nlohmann::json*> none_;const nlohmann::json* world_;
public:
  explicit WorldIndex(const nlohmann::json& world):world_(&world) {
    rows_.reserve(world.size());for(const auto& b:world)rows_[b.at("id").get<std::string>()].push_back(&b);
  }
  const nlohmann::json& world() const {return *world_;}
  const std::vector<const nlohmann::json*>& at(const std::string& id) const {const auto it=rows_.find(id);return it==rows_.end()?none_:it->second;}
  const std::vector<const nlohmann::json*>& at(const nlohmann::json& id) const {return id.is_string()?at(id.get_ref<const std::string&>()):none_;}
};
}
