#ifndef SCAN_MATCH
#define SCAN_MATCH

#include "VoxelKey.h"
#include "tsdfMap.h"
// #include "tsdfVoxel.h"

class scanMatcher  {
    public:
        scanMatcher();

        ~scanMatcher() = default;

        // void getObservedPoints(const std::unordered_map<VoxelKey, float>& tsdf_voxels){
        //     tsdf_voxels_ = tsdf_voxels;
        // }


        // void getMap(const std::unordered_map<VoxelKey, float>& tsdf_map){
        //     tsdf_map_ = tsdf_map;
        // }

        bool match(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, Transformation& scan_match, Eigen::Matrix<float, 6, 6>& cov);

        

    private:
        // std::unordered_map<VoxelKey, float> tsdf_voxels_; // here float contains the sdf value
        std::shared_ptr<Parameter> params_;
        std::shared_ptr<tsdfMap> tsdf_map_;

        void mergePointCloud(const std::vector<Point3D>& point_cloud, std::vector<Point3D>& merged_point_cloud);

        bool optimize(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, Transformation& scan_match, Eigen::Matrix<float, 6, 6>& cov);

        bool computeGrad(const std::vector<Point3D>& points, const Eigen::Matrix<float, 3, 3>& R, const Eigen::Matrix<float, 3, 1>& t, float& c, Eigen::Matrix<float, 6, 6>& A, Eigen::Matrix<float, 6, 1>& b, int& n );




};






#endif