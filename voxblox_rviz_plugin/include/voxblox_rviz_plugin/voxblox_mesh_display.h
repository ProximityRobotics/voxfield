#ifndef VOXBLOX_RVIZ_PLUGIN_VOXBLOX_MESH_DISPLAY_H_
#define VOXBLOX_RVIZ_PLUGIN_VOXBLOX_MESH_DISPLAY_H_

#include <memory>

#include <rviz_common/message_filter_display.hpp>
#include <voxblox_msgs/msg/mesh.hpp>

#include "voxblox_rviz_plugin/voxblox_mesh_visual.h"

namespace voxblox_rviz_plugin {

class VoxbloxMeshVisual;

class VoxbloxMeshDisplay
  : public rviz_common::MessageFilterDisplay<voxblox_msgs::msg::Mesh> {
  Q_OBJECT
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  VoxbloxMeshDisplay();
  virtual ~VoxbloxMeshDisplay() = default;

 protected:
  void reset() override;
  void fixedFrameChanged() override;

 private:
  void processMessage(std::shared_ptr<const voxblox_msgs::msg::Mesh> msg) override;
  bool updateTransformation(const builtin_interfaces::msg::Time& stamp);

  std::unique_ptr<VoxbloxMeshVisual> visual_;

  // Allows the user to still clear the mesh by clicking this property
  rviz_common::properties::BoolProperty visible_property_;
  Q_SLOT void visibleSLOT();
};

}  // namespace voxblox_rviz_plugin

#endif  // VOXBLOX_RVIZ_PLUGIN_VOXBLOX_MESH_DISPLAY_H_
