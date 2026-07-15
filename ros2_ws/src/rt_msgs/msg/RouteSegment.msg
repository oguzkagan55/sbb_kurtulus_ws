# Rota grafinden cozulen tek bir NavigateThroughPoses bacagi (ROTA_PLANLAYICI_PLANI.md M4).
# end_type VIA disindaysa bacak burada biter (bkz. route_graph.py resample() - VIA segment
# bolmez, tipli hedefler boler).
uint8 END_VIA=0
uint8 END_PASSENGER=1
uint8 END_PARK_ENTRANCE=2
uint8 END_FINISH=3

geometry_msgs/PoseStamped[] poses   # map frame, teget yaw - NavigateThroughPoses.Goal.poses'a dogrudan
uint8 end_type
string end_name
