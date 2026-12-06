uint8 PHASE_ACCEPTED=1
uint8 PHASE_TERMINAL=2

uint8 RESULT_PENDING=255

uint8 REASON_NONE=0
uint8 REASON_REACHED=1
uint8 REASON_INITIAL_UNREACHABLE=2
uint8 REASON_TRAJECTORY_UNREACHABLE=3
uint8 REASON_TIMEOUT=4
uint8 REASON_CANCELED=5
uint8 REASON_SUPERSEDED=6

uint8 phase
unique_identifier_msgs/UUID goal_id
# Original requested Cartesian coordinates in metres, expressed in frame_id.
geometry_msgs/Point target
string frame_id
# Both times use the controller's ROS clock. finished_at is zero until terminal.
builtin_interfaces/Time accepted_at
builtin_interfaces/Time finished_at
# action_msgs/GoalStatus code and SetPosition.Result status, respectively.
# result_status is RESULT_PENDING for the accepted event.
uint8 action_status
uint8 result_status
uint8 reason
string detail
