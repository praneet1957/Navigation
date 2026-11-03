#ifndef ESDF_VOX
#define ESDF_VOX

#include "VoxelKey.h"
#include <array>


class esdfVoxel : public VoxelKey {
    public:
        esdfVoxel() = default;

        ~esdfVoxel() = default;

        esdfVoxel(const VoxelKey& key,const float& dist);

        float getDistance() const {return distance;}

        bool isObserved() const {return observed;}

        bool isFixed() const {return fixed;}

        void getParentDir(Eigen::Vector3i& dir) const {dir = parent_direction;}
        const Eigen::Vector3i& getParentDir() const { return parent_direction; }

        void updateDistance(const float& dis){distance = dis;}

        void setObservedStatus(const bool observed_status){observed = observed_status;}

        void setFixedStatus(const bool fixed_status){fixed = fixed_status;}

        void setParentDir(const Eigen::Vector3i& dir){parent_direction = dir;}

    private:
        float distance = 10000.0f;
        bool observed  = false;
        bool fixed     = false;
        Eigen::Vector3i parent_direction = Eigen::Vector3i::Zero();

};

#endif
