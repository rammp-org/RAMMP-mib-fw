idf_component_register(SRCS "src/differential_drive.cpp" "src/diff_drive_odometry.cpp"
                            "src/wheel_angle_filter.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES base_component)
