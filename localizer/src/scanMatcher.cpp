#include "scanMatcher.h"

scanMatcher::scanMatcher(){
    params_ = Parameter::getInstance();
    tsdf_map_ = tsdfMap::getInstance();
}

void scanMatcher::mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud ){
    std::unordered_map<VoxelKey, Point3D, VoxelKeyHash> avg_pt_cloud;
    std::unordered_map<VoxelKey, int, VoxelKeyHash> num_visits;
    float resolution = params_->getResolution();

    for (const auto& point : point_cloud){
        VoxelKey vox_key;
        vox_key.worldToVoxelKey(point, resolution);
        if (avg_pt_cloud.find(vox_key) == avg_pt_cloud.end()){
            avg_pt_cloud[vox_key] = point;
            num_visits[vox_key]   = 1;
        } else {
            avg_pt_cloud[vox_key] = (avg_pt_cloud[vox_key] * num_visits[vox_key] + point)/( num_visits[vox_key] + 1);
            num_visits[vox_key]   += 1;
        }
    }

    // convert to vector
    merged_point_cloud.clear();
    for(const auto& [vox, pt] : avg_pt_cloud){
        merged_point_cloud.push_back(pt);
    }
}

bool scanMatcher::match(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, Transformation& scan_match, Eigen::Matrix<float, 6, 6>& cov){
    std::vector<Point3D> merged_pt_cloud;
    mergePointCloud(point_cloud, merged_pt_cloud);

    // scan match point cloud
    if (optimize(merged_pt_cloud, world_T_sensor, scan_match, cov)) return true;

    return false;
}


bool scanMatcher::optimize(const std::vector<Point3D>& pts, const Transformation& world_T_sensor, Transformation& scan_match, Eigen::Matrix<float, 6, 6>& cov ){
    Eigen::Matrix<float, 6, 6> A = Eigen::Matrix<float, 6, 6>::Zero();
    Eigen::Matrix<float, 6, 6> A_undamped = Eigen::Matrix<float, 6, 6>::Zero();

    Eigen::Matrix<float, 6, 1> b = Eigen::Matrix<float, 6, 1>::Zero();
    // Eigen::Matrix<float, 6, 1> Z = Eigen::Matrix<float, 6, 1>::Zero();
    Eigen::Matrix<float, 3, 3> R = world_T_sensor.block<3,3>(0,0);
    Eigen::Matrix<float, 3, 1> t = world_T_sensor.block<3,1>(0,3);
    float c = 0.0f;
    int n = 0;

    for(int iter = 0; iter < params_->getMaxItersScanMatch(); iter++){
        if (!computeGrad(pts, R, t, c, A, b, n)) return false;
        A_undamped = A;
        A.diagonal().array()            += params_->getDampingCoeffScanMatch();            // damping
        Eigen::Matrix<float, 6, 1> delta = -A.ldlt().solve(b);

        const Eigen::Vector3f w = delta.head<3>();
        float angle =  w.norm();
        if (angle > 1e-9f) R = Eigen::AngleAxisf(angle, w / angle).toRotationMatrix() * R;
        t += delta.tail<3>();

        if (delta.tail<3>().norm() < params_->getConvergenceTranslationScanMatch() &&
            angle < params_->getConvergenceRotationScanMatch()) break;
    } 

    // A = Σ JᵀJ is the information matrix of the least-squares problem
    // A-1 is the variance measure
    scan_match = Transformation::Identity();
    cov = A_undamped.ldlt().solve(Eigen::Matrix<float, 6, 6>::Identity());
    cov *= c / std::max(n - 6, 1);

    scan_match.block<3,3>(0, 0) = R;
    scan_match.block<3,1>(0, 3) = t;

    return true;

}

bool scanMatcher::computeGrad(const std::vector<Point3D>& points,const Eigen::Matrix<float, 3, 3>& R, const Eigen::Matrix<float, 3, 1>& t, float& c, Eigen::Matrix<float, 6, 6>& A, Eigen::Matrix<float, 6, 1>& b, int& n ){
    float d;
    A = Eigen::Matrix<float, 6, 6>::Zero();
    b = Eigen::Matrix<float, 6, 1>::Zero();
    c = 0.0f;
    n = 0;

    for (const auto& pt : points){
        Vec3D g;
        const Eigen::Vector3f r = R * pt ;
        const Point3D p = r + t ;

        if (!tsdf_map_->getDistanceAndGradient(p, d, g)) continue;
        c += d * d;
        Eigen::Matrix<float, 6, 1> J;
        // Jacobian of ψ w.r.t. the pose step δ = (ω, v), applied as R ← Exp(ω)·R, t ← t + v.
        //   Exp(ω) ≈ I + [ω]×   ⇒   q(δ) ≈ q + ω × r + v            (r = R·pt, q = r + t)
        //   ψ(q + Δq) ≈ ψ(q) + gᵀΔq = ψ(q) + g·(ω × r) + g·v        (g = ∇ψ(q))
        //   g·(ω × r) = ω·(r × g)   (scalar triple product, cyclic)
        //   ⇒ ∂ψ/∂ω = r × g,   ∂ψ/∂v = g   ⇒   J = [ r × g , g ]  (1×6)
        J << r.cross(g), g;  //  6 x 1
        A += J * J.transpose();
        b += J * d;
        n =  n + 1;
    }

    if (n < params_->getMinPtsScanMatch()) return false;
    return true;
}