#Robot Stats
uint8 batterypercentage

uint8 dockstatus
uint8 UNDOCKED = 0
uint8 DOCKING = 1
uint8 DOCKED = 2

uint8 robotstatus
#use actionlib status

# Raw DataStore_Battery1Voltage and DataStore_Battery1CurrentDraw readings.
# NaN until the AGV reports them.
float32 battery_voltage
float32 current_draw
