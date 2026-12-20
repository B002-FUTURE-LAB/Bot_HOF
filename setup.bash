# Ambiente ROS 2 do PC para o TurtleBot 4 (fonte unica: dashboard, agente do
# host, Nav2, RViz e scripts carregam este arquivo).
#
# O ROS do PC fica em loopback; o container future_lab_zenoh leva o trafego ate
# o robo por TCP (porta 7447). Sem esse container, o robo nao aparece aqui.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/config/cyclonedds_loopback.xml"
# Restos da configuracao FastDDS + Discovery Server.
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_AUTOMATIC_DISCOVERY_RANGE
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_BUILTIN_TRANSPORTS
