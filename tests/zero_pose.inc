// 仅在隔离回放的 publish_odometry 内插入。保留速度、偏置、重力和外参状态。
if (effct_feat_num >= 50 && res_mean_last < 0.20 && std::getenv("LIO_ZERO_STAMP")) {
    static const double target = std::stod(std::getenv("LIO_ZERO_STAMP"));
    static std::ofstream audit(std::getenv("LIO_ZERO_CSV"));
    static double first = -1;
    if (lidar_end_time >= target) {
        const bool reset = first < 0;
        if (reset) {
            first = lidar_end_time;
            P.topRows(6).setZero();
            P.leftCols(6).setZero();
            kf.change_P(P);
        }
        audit << std::setprecision(17) << lidar_end_time << ',' << lidar_end_time - first;
        for (int i=0; i<3; ++i) audit << ',' << state_point.pos(i);
        const auto rot = state_point.rot.matrix();
        for (int i=0; i<3; ++i)
            for (int j=0; j<3; ++j) audit << ',' << rot(i,j);
        for (int i=0; i<6; ++i)
            for (int j=0; j<6; ++j) audit << ',' << P(i,j);
        audit << std::endl;
    }
}
