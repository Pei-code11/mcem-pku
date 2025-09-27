CURDIR=$( cd "$( dirname "$0" )" && pwd ); 
echo -e "\033[0;32mBuild: ${CURDIR} \033[0m";

# 检测 CMake 版本
MAJOR_VERSION=$(cmake --version 2>&1 | grep version | awk '{print $3}' | awk -F '.' '{print $1}')
# if [ "$MAJOR_VERSION" -ge 3 ] 2>/dev/null; then
    CMAKE=cmake
# elif [ "$(cmake3 --version 2>&1 | grep version | awk '{print $3}' | awk -F '.' '{print $1}')" -ge 3 ] 2>/dev/null; then
   # CMAKE=cmake3
#else
   # echo "Error: CMake >=3.0 not found"
   # exit 1
#fi
# 构建配置
MODE=Debug
OUTPUT=build
CMAKE_FLAGS=()
CMAKE_FLAGS+=( "-DCMAKE_BUILD_TYPE=$MODE" )
CMAKE_FLAGS+=( "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON" )
CMAKE_FLAGS+=( "-DCMAKE_RUNTIME_OUTPUT_DIRECTORY=${CURDIR}/${OUTPUT}/bin" )
CMAKE_FLAGS+=( "-DCMAKE_ARCHIVE_OUTPUT_DIRECTORY=${CURDIR}/${OUTPUT}/lib" )
CMAKE_FLAGS+=( "-DCMAKE_CONFIGURATION_TYPES=Debug;Release" )  # 支持多配置

# 生成 VS2022 解决方案（关键修改）
if ! ${CMAKE} -G "Visual Studio 17 2022" -A x64 -H${CURDIR} -B"${CURDIR}/${OUTPUT}" "${CMAKE_FLAGS[@]}";
then
  echo -e "\033[1;31mFailed to generate VS2022 solution \033[0m"
  exit 1;
fi
echo -e "\033[0;32mVS2022 solution generated in ${CURDIR}/${OUTPUT} \033[0m";