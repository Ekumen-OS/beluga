# Beluga SLAM

`beluga_slam` provides a C++ frontend for one planar LiDAR. Submit deskewed
polar scans with timestamped body extrinsics. The first valid scan adds an
SE(2) pose prior. Subsequent eligible scans are matched against the last
accepted keyframe and add relative factors to the same connected track.

Configure a finite, positive-definite anchor covariance and the LiDAR range
noise standard deviation. Per-match measurement covariance is conditional
on the final correspondences, normals and robust weights. The bounded
diagnostic trace reports decisions and the number of overwritten records.

The frontend writes the graph on the serialized compute thread.
`TakeDiagnostics()` drains the trace and resets the loss counter.
