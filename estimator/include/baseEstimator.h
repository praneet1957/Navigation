#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include "utilities.h"
#include "parameters.h"
#include <Eigen/Geometry>


class Estimator {
    public:
        Estimator() = default ;

        virtual ~Estimator() = default ;

        virtual void processImu(const float& wz, const double& t_measured) = 0;

        virtual void processWheelEncoders(const float& wr,const float& wl, const double& t_measured)= 0;

        virtual bool getPoseAt(Transformation& world_T_robot, const double& t)=0;

        virtual bool getLatest(Transformation& world_T_robot, Twist& robot_twist)=0;

        virtual void processOdometry(const Transformation& world_T_robot, const Twist& twist, const double& t )=0;

        virtual bool predictTo(const double& t)=0;

        virtual void processScanMatching(const Transformation& world_T_robot, const Eigen::Matrix<float, 6, 6>& cov, const double& t_measured)=0;


    protected:
        static std::shared_ptr<Estimator> estimator_;

    private:
        int i;


};


#endif