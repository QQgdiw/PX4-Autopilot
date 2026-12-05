px4_add_module(
	MODULE modules__medium_hybrid
	MAIN medium_hybrid
	SRCS MediumHybrid.cpp Sp15Bus.cpp
	MODULE_CONFIG module.yaml
)
