# Health of one robot's link to the bridge, published once a second.
# Today only the USB bench link reports this.

string LINK_TYPE_USB = "usb"

string link_type
# e.g. /dev/ateam_bench
string device
bool port_open
# robot id from the image's HelloRequest; -1 before the first hello
int32 robot_id
# a radio connection holds the same robot id, so this link publishes under
# the bench namespace instead of the normal robot topics
bool id_clash

# over the last report period
float32 rx_packets_per_s
float32 rx_bytes_per_s
# extended telemetry timestamp step, largest over the period
uint32 max_timestamp_step_us

# totals since the bridge started
uint64 rx_packets
uint64 tx_packets
uint64 crc_errors
uint64 framing_errors
# extended telemetry timestamp steps over 1.5 ms
uint64 timestamp_gaps
# packets that decoded but could not be converted or routed
uint64 dropped_packets
uint64 reopens
