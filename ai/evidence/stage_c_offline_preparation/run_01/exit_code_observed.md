# Run 01 exit observation

The full pytest command returned exit code 1. The saved pytest trace records three collection errors in test_week10_protocol while importing the installed pandas package: that pandas build requires NumPy >=2.0.2, but the ROS-compatible numpy_abi shim supplies NumPy 1.26.4. The wrapper's exit_codes.txt contains an empty field because its PIPESTATUS capture was faulty; this note records the observed tool exit code and does not overwrite that file.
