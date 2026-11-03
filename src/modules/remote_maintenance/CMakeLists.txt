set(ram_probe_object ${CMAKE_CURRENT_BINARY_DIR}/RamProbe.o)
# Isolated assembler: the PX4 module-wide forced C visibility header is not
# assembler-safe. No normal kernel headers or runtime may enter this blob.
add_custom_command(OUTPUT ${ram_probe_object}
	COMMAND ${CMAKE_ASM_COMPILER} -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
		-c ${CMAKE_CURRENT_SOURCE_DIR}/RamProbe.S -o ${ram_probe_object}
	COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/audit_ram_probe.py
		${ram_probe_object} ${CMAKE_OBJDUMP} ${CMAKE_NM}
	DEPENDS RamProbe.S audit_ram_probe.py
	VERBATIM
)
set_source_files_properties(${ram_probe_object} PROPERTIES GENERATED TRUE EXTERNAL_OBJECT TRUE)
px4_add_module(
	MODULE modules__remote_maintenance
	MAIN remote_maintenance
	STACK_MAIN 9000
	SRCS RemoteMaintenance.cpp Sha256.cpp ${ram_probe_object}
	DEPENDS version
)
target_include_directories(modules__remote_maintenance PRIVATE
	${PX4_SOURCE_DIR}/src/modules/mavlink/mavlink/pymavlink/generator/C/include_v2.0)
