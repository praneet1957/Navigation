#include "VoxelKey.h"

VoxelKey::VoxelKey(){
    x_ = 0;
    y_ = 0;
    z_ = 0;
}

VoxelKey::VoxelKey(VoxelIndex x, VoxelIndex y, VoxelIndex z){
    x_ = x;
    y_ = y;
    z_ = z;
}


