px4_add_module(
	MODULE drivers__sdam
	MAIN sdam
	SRCS SDAM.cpp
	MODULE_CONFIG module.yaml
	DEPENDS drivers_rangefinder
)
