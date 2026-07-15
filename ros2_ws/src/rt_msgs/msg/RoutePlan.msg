# route_planner_node'un cozdugu tam rota (ROTA_PLANLAYICI_PLANI.md M4). /planning/route,
# TRANSIENT_LOCAL latched - decision_node reroute'u route_id ile ayirt eder.
std_msgs/Header header
uint32 route_id        # her cozumde artar
uint32 waypoint_offset # segments[0]'ın özgün görev waypoint dizisindeki indeksi
bool feasible           # false: ulasilamaz - arac durur, dogaclama yok
string error
RouteSegment[] segments
