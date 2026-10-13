#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>

#include <iostream>

// VoxelGrid allocates output storage in the installed PCL library, while the
// mapper releases it in this package. Exercise that ABI boundary with populated
// clouds: replacing an idle mapper does not cover its allocator compatibility.
int main() {
  using Cloud = pcl::PointCloud<pcl::PointXYZINormal>;
  Cloud::Ptr input(new Cloud);
  for (int i = 0; i < 3000; ++i) {
    pcl::PointXYZINormal point{};
    point.x = 1.0f + (i % 30) * 0.07f;
    point.y = 1.0f + ((i / 30) % 10) * 0.07f;
    point.z = 1.0f + (i / 300) * 0.07f;
    input->push_back(point);
  }

  pcl::VoxelGrid<pcl::PointXYZINormal> filter;
  filter.setLeafSize(0.2f, 0.2f, 0.2f);
  filter.setInputCloud(input);
  for (int iteration = 0; iteration < 20; ++iteration) {
    Cloud::Ptr output(new Cloud);
    filter.filter(*output);
    if (output->empty() || output->size() >= input->size()) {
      std::cerr << "VoxelGrid must produce a nonempty, downsampled cloud\n";
      return 1;
    }
    // Previously SIGSEGV: AVX-enabled Eigen aligned_free() interpreted PCL's
    // plain malloc header as a pointer. This must succeed for mapper restart.
    output.reset();
  }
  std::cout << "Populated PCL clouds released successfully\n";
  return 0;
}
