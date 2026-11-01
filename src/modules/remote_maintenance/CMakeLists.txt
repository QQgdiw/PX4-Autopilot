px4_add_module(
	MODULE modules__remote_maintenance
	MAIN remote_maintenance
	STACK_MAIN 9000
	SRCS RemoteMaintenance.cpp Sha256.cpp
	DEPENDS version
)
target_include_directories(modules__remote_maintenance PRIVATE
	${PX4_SOURCE_DIR}/src/modules/mavlink/mavlink/pymavlink/generator/C/include_v2.0)
