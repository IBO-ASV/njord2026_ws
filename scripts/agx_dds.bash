# Source after ROS setup, with ground or vessel as the argument.
njord_configure_agx_dds() {
  local agx_address agx_route ground_address interfaces
  case "${1:-}" in
    vessel)
      interfaces='<NetworkInterface name="end0" presence_required="false" priority="10"/>
        <NetworkInterface name="wlP1p1s0" presence_required="false" priority="0"/>'
      ;;
    ground)
      if [[ -z "${NJORD_GROUND_CYCLONEDDS_URI:-}" ]]; then
        # Select the Ground interface on the route to the AGX sharing client.
        agx_address="${NJORD_AGX_ADDRESS:-192.168.1.233}"
        if ! agx_route=$(ip -4 route get "$agx_address"); then
          echo "No IPv4 route to AGX at $agx_address. Check the Ground network connection or NJORD_AGX_ADDRESS." >&2
          return 1
        fi
        ground_address=$(awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' <<< "$agx_route")
        if [[ ! "$ground_address" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
          echo "Cannot select DDS interface for $agx_address; set NJORD_GROUND_CYCLONEDDS_URI explicitly." >&2
          return 1
        fi
        if [[ -z "${NJORD_AGX_ADDRESS:-}" ]] &&
           [[ ! "$ground_address" =~ ^192\.168\.1\.[0-9]+$ || "$agx_route" == *" via "* || "$ground_address" == "$agx_address" ]]; then
          echo "Expected a direct route to AGX at $agx_address from 192.168.1.0/24. Found: ${agx_route%%$'\n'*}" >&2
          echo "Check the Ground Ethernet sharing connection, or set NJORD_AGX_ADDRESS for a different network." >&2
          return 1
        fi
        interfaces="<NetworkInterface address=\"${ground_address}\" prefer_multicast=\"true\"/>"
        echo "Ground DDS interface address: $ground_address (route to $agx_address)" >&2
      fi
      ;;
    *) echo 'Usage: source agx_dds.bash ground|vessel' >&2; return 64 ;;
  esac
  # Keep standard SPDP discovery. The default data group reached only Wi-Fi on the Deco pair.
  if [[ "$1" == ground && -n "${NJORD_GROUND_CYCLONEDDS_URI:-}" ]]; then
    export CYCLONEDDS_URI="$NJORD_GROUND_CYCLONEDDS_URI"
  else
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General>
    <Interfaces>$interfaces</Interfaces>
    <MulticastRecvNetworkInterfaceAddresses>all</MulticastRecvNetworkInterfaceAddresses>
    <AllowMulticast>true</AllowMulticast>
    <RedundantNetworking>true</RedundantNetworking>
  </General><Discovery>
    <DefaultMulticastAddress>239.192.126.1</DefaultMulticastAddress>
    <SPDPInterval>1s</SPDPInterval>
    <ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
  </Discovery></Domain></CycloneDDS>"
  fi
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=126 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
}
njord_configure_agx_dds "$@"
