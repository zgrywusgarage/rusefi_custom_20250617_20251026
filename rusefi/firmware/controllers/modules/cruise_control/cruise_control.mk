MODULES_INC += $(PROJECT_DIR)/controllers/modules/cruise_control
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/cruise_control/cruise_control.cpp
MODULES_INCLUDE += \#include "cruise_control.h"\n
MODULES_LIST += CruiseControlModule,

DDEFS += -DMODULE_CRUISE_CONTROL


