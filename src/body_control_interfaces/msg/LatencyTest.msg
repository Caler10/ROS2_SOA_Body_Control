# Latency test message for performance measurement
# Used by latency_echo_node for ping-pong RTT measurement

builtin_interfaces/Time send_time    # Timestamp when message was sent (nanosecond precision)
uint32 seq                           # Sequence number for matching and loss detection
uint32 payload_size                  # Actual payload bytes used (for variable-size tests)
uint8[256] payload                   # Variable-size payload buffer (max 256 bytes)
