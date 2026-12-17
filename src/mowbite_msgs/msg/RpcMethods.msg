# The RPC methods a node answers. A new list replaces the old one of that node.
string node_id
string[] methods
# Those only for the accounts of the app, over rpc/app/<account>/request while the login has a password; never also
# in methods.
string[] app_methods
