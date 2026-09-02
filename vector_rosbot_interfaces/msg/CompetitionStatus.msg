uint8 WAITING_FOR_TARGETS=0
uint8 READY=1
uint8 NAVIGATING_TO_LIVING_ROOM=2
uint8 SCANNING_AND_COUNTING=3
uint8 REPORTING=4
uint8 NAVIGATING_TO_TABLE=5
uint8 SELECTING_GRASP_TARGET=6
uint8 PICKING_AND_PLACING=7
uint8 DONE=8
uint8 ERROR=9

std_msgs/Header header
uint8 state
string state_name
string detail
float32 elapsed_sec
string[] target_classes

