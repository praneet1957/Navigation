#ifndef MAPPER
#define MAPPER

#include <vector>
#include <memory>
#include "utilities.h"

class Mapper{
    public:
        Mapper() = default;

        virtual ~Mapper() = default;

        virtual void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor)=0;

        static std::shared_ptr<Mapper> mapper_;

    private:

        bool width = true;





};



#endif 