# UDP protocol v2/v3

This application protocol carries explicitly encoded fields, not native C/C++ structures and not ROS CDR. Integers and IEEE-754 binary64 fields use big endian. Raw image bytes retain the declared Image.is_bigendian and row padding. Both peers must run compatible protocol code.

## Datagram header (64 bytes)

| Byte offset | Length | Meaning |
|---|---|---|
| 0 | 4 | Magic 0x4c334757 / ASCII L3GW |
| 4 | 1 | Version = 2 (unprotected) or 3 (image XOR FEC) |
| 5 | 1 | Message type |
| 6 | 1 | Source clock: 0 unknown, 1 steady, 2 system |
| 7 | 1 | Flags: 0 raw, 1 zlib-compressed depth (raw or aligned), 2 JPEG |
| 8 | 8 | Nonzero random sender session |
| 16 | 8 | Nonzero sequence within session, shared by the two eyes for stereo |
| 24 | 8 | Sender Unix/system time ns, sampled before packetization |
| 32 | 8 | Output header time ns (Unix/system; 0 for unstamped streams) |
| 40 | 8 | Original steady header time ns for IMU/odom; otherwise 0 |
| 48 | 4 | Full wire payload length |
| 52 | 4 | zlib CRC32 of full wire payload |
| 56 | 2 | Fragment index, starting at 0 |
| 58 | 2 | Total datagram count, including v3 parity datagrams |
| 60 | 2 | This fragment's payload length |
| 62 | 2 | v2: reserved = 0; v3: data-fragment count |

Max datagram 1200 bytes; max fragment data 1136. All but the last data fragment must have exactly 1136 bytes. Max message payload 16 MiB, max 4 concurrent assemblies and 32 MiB allocated per reassembler. Assembly expires 250 ms after the first fragment is received, without retries. Frame loss is acceptable; partial image publication is forbidden. Sequences are assigned at Sender admission. Sender logs separately count replacement in the latest-only queue.

Protocol v3 is only valid for image types. It appends one 1136-byte XOR parity datagram to every group of up to ten data fragments. Parity indices start at `data_fragment_count`, in group order. A receiver can reconstruct exactly one missing data fragment in each group; two or more losses in the same group remain incomplete and are rejected at the normal deadline. The original full-payload CRC is verified after recovery, so corrupt recovery cannot be published. A complete frame may be published before trailing parity arrives; such parity is counted separately as late/redundant FEC, not as an old business packet. The receiver accepts both v2 and v3, permitting receiver-first deployment; a v2 receiver rejects v3.

On the telemetry channel this implementation restricts full payload to 1136 bytes, which fits the current IMU, odometry and RealSense calibration. Very long frame IDs or unusually large calibration messages exceeding this bound are rejected. Image fragments only arrive on the image channel. CRC validates accidental corruption, not sender authenticity. Protocol v1 is rejected.

## Type IDs and payloads

Strings and byte arrays have a u32 length followed by that many bytes. Max string length is 4096. ROS Header = signed seconds carried as u32 two's complement, u32 nanoseconds, frame string. Components x/y/z/w and covariances are f64, retaining original units/signs. Finite floats are required; unsupported/non-finite inputs are dropped and counted as invalid at the receiver.

- 1 Heartbeat: length-prefixed string `lite3_sensor_gateway/2`.
- 2 IMU: header, quaternion xyzw, orientation covariance[9], angular xyz, angular covariance[9], acceleration xyz, acceleration covariance[9].
- 3 Odometry: header, child frame string, position xyz, quaternion xyzw, pose covariance[36], linear xyz, angular xyz, twist covariance[36].
- 4 Ultrasound: f64 raw value.
- 5 Handle: linear xyz, angular xyz.
- 6 Depth: header, u32 height, u32 width, encoding string (`16UC1`), u8 bigendian, u32 step, f64 metres/count scale, length-prefixed image data. Dimensions <=8192, step>=2*width, exact step*height data size. If flag=1, whole payload is replaced by a u32 uncompressed byte count followed by zlib-compressed bytes. Decompression rejects declared lengths over 16 MiB and mismatched resulting lengths.
- 7 CameraInfo: header, u32 height/width, distortion model string, u32 D count (<=64), D floats, K[9], R[9], P[12], u32 binning x/y, u32 ROI x/y/height/width, u8 do_rectify.
- 8 Color: with flag 0, header, u32 height/width, encoding string (`rgb8` or `bgr8`), u8 bigendian, u32 step, and length-prefixed raw image data; row padding is preserved. With flag 2, the payload is a bounded metadata header followed by a JPEG byte array. The receiver decodes it back to the declared `rgb8`/`bgr8` ROS image before publication.
- 9 AlignedDepth: same payload and optional zlib compression as type 6, with its own sequence and topic.
- 10 ColorInfo: same payload as type 7, for RGB calibration.
- 11 AlignedInfo: same payload as type 7, for depth aligned to RGB.
- 12 TimeRequest: dog system send time t1 (u64 ns). Sent from a temporary dog UDP port to the PC telemetry port.
- 13 TimeResponse: t1, PC receive time t2, PC send time t3 (three u64 ns). Returned to the requesting dog port; dog samples t4 on receipt.
- 14 ClockStatus: qualified (u8), signed dog-to-PC offset (u64 two's complement), bound/RTT/mapping uncertainty/probe age/jump count (five u64), followed by optional sender probe sent/accepted/rejected/ignored/good-sample counters (five u64). New receivers accept both the original and extended payload during receiver-first deployment.
- 15 CameraTf: u8 count (five required for publication), then repeated parent/child frame strings, translation xyz and quaternion xyzw (all f64). The allowed edges are `camera_link` to depth/color/aligned-depth-to-color frames, `camera_depth_frame` to its optical frame, and `camera_aligned_depth_to_color_frame` to `camera_color_optical_frame`. No timestamp is transmitted. Sender replays the complete set every second so a restarted receiver can recover.
- 16–22: one byte Bool (0 or 1), respectively imu/odom/odom2/joint/ultrasound/realsense/lidar source status.
- 24 InfraLeft and 25 InfraRight: JPEG image payload with the metadata layout of type 8, encoding `mono8` and flag 2. The eyes share a session, sequence and source timestamp. Each eye is independently fragmented and CRC checked. The stereo Receiver retains up to four partial pairs for at most 250 ms from the first fragment and publishes only fully decoded pairs with matching source times.
- 26 InfraLeftInfo and 27 InfraRightInfo: `CameraInfo` payload as in type 7. The Receiver repeats the appropriate cached calibration with the source stamp of each published eye.
- 28 StereoTf: payload as in type 15 with the four camera-internal edges `camera_link → camera_infraN_frame → camera_infraN_optical_frame` for N=1,2. Stereo and RGB-D retain separate TF type IDs and use the same heartbeat.

The receiver establishes a new session only from a complete, valid heartbeat. It remembers the most recent 128 retired sessions to reject delayed packets after restart. It discards duplicate or older completed sequences for each stream. A new session clears source freshness, cached calibration and unfinished frames, and publishes false statuses until updates arrive. Late joiners recover at the next heartbeat; there is no handshake, ACK or retransmission.

No motion-control types exist. The receiver only replies to time probes from the configured sender IP. The sender's dedicated probe thread accepts replies only from the configured PC telemetry IP/port and matching session/sequence/t1. Clock probes do not carry sensor data or motion commands. A bounded `clock_holdover_seconds` preserves the last qualified estimate across short scheduling tails; local clock steps, ClockStatus freshness and heartbeat freshness remain independent fail-closed gates.
