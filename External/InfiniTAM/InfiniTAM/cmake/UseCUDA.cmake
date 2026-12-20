#################
# UseCUDA.cmake #
#################

IF(NOT WITH_CUDA)
  ADD_DEFINITIONS(-DCOMPILE_WITHOUT_CUDA)
ENDIF()
