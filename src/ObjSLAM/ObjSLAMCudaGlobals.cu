#include "ObjSLAMVoxelSceneParams.h"
#include <External/InfiniTAM/InfiniTAM/ORUtils/CUDADefines.h>

__device__ bool sceneIsBackgroundDevice = false;

#ifndef __CUDA_ARCH__
void ObjSLAMSyncCudaSceneBackground() {
    ORcudaSafeCall(cudaMemcpyToSymbol(sceneIsBackgroundDevice, &sceneIsBackground, sizeof(bool)));
}
#endif
