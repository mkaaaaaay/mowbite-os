# bridge/rpc/request: a JSON-RPC call for a method a node registered on bridge/rpc/methods. Every node gets every
# call and answers only its own methods.
string method
# The params as JSON text, empty without params.
string params
# Empty when the caller sent no id.
string id
# Who sent it: the token of its response topic (rpc/response/<client>), empty without one; the account of the app on
# whose branch it came (rpc/app/<account>/request), empty for every other way. Only account may grant a right.
string client
string account
# It came from away (rpc/remote/<client>/request).
bool remote
# It gave back the mark of a robot_state/json: latch_count is the one of that state, else 0.
bool marked
uint32 latch_count
