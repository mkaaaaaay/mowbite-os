#ifndef MOWBITE_BRIDGE_METHOD_TABLE_H
#define MOWBITE_BRIDGE_METHOD_TABLE_H

#include <map>
#include <set>
#include <string>
#include <vector>

namespace mowbite_bridge {

// Where a method is answered: in the bridge, by a node over bridge/rpc/request, by mowbite-host on the broker (the
// bridge stays silent), or nowhere.
enum class Route { kLocal, kNode, kHost, kUnknown };

class MethodTable {
 public:
  void AddLocal(const std::string& method);
  // The methods a node offers, replacing its earlier list; both lists empty remove the node. app: those only for the
  // accounts of the app, over rpc/app/<account>/request.
  void SetNode(const std::string& node, const std::vector<std::string>& methods,
               const std::vector<std::string>& app = {});
  // The methods mowbite-host answers itself, replacing its earlier list; only firmware.*, host.* and update.* count.
  void SetHost(const std::vector<std::string>& methods);
  // The methods a node offers now, app ones among them, none for a node without a list.
  const std::set<std::string>& Of(const std::string& node) const;
  // The bridge's own methods come first.
  Route Find(const std::string& method) const;
  // Offered only over rpc/app/<account>/request.
  bool IsApp(const std::string& method) const;
  // Every method once, sorted, without the app ones.
  std::vector<std::string> All() const;
  // Every app method once, sorted.
  std::vector<std::string> App() const;

 private:
  std::set<std::string> local_;
  std::map<std::string, std::set<std::string>> nodes_;
  // The app methods of each node, also in nodes_.
  std::map<std::string, std::set<std::string>> app_;
  std::set<std::string> host_;
};

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_METHOD_TABLE_H
