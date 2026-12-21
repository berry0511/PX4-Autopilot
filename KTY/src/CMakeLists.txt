# PX4 visits src/ even for a message-only external tree. KTY modules
# remain in src/modules, selected by the native board Kconfig.
set(config_module_list_external "" PARENT_SCOPE)
