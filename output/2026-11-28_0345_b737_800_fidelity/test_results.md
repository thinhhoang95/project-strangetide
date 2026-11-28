# Repository test suite

`ctest --test-dir build/windows-release --output-on-failure -j 4` passed all 99 tests. The existing suite covers the aircraft schema and validation, engine table lookups, dynamics, and route integration. The new package is exercised directly in the separate SGN–HAN simulator run. [CTest log](ctest.log) · [Trajectory results](trajectory_results.md)
