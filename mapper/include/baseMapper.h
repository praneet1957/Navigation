#ifndef MAPPER
#define MAPPER

#include <vector>
#include <memory>
#include "utilities.h"
#include "VoxelKey.h"
#include "parameters.h"

class Mapper{
    public:
        Mapper();

        virtual ~Mapper() = default;

        virtual void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor)=0;

        static std::shared_ptr<Mapper> mapper_;

    private:
        std::shared_ptr<Parameter> params_;

    protected:
        void transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points);

        void mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud );

};



#endif 