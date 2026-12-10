# Stato presenza MR24HPC1
uint8 PRESENCE_NONE = 0
uint8 PRESENCE_STATIC = 1
uint8 PRESENCE_MOVING = 2

# Direzione movimento MR24HPC1
int8 DIR_MOVING_AWAY = -1
int8 DIR_NONE = 0
int8 DIR_APPROACHING = 1

uint8 presence_state
uint8 movement_energy
int8 direction
bool ir_obstacle
