#include "custom_perception/processing_stage.hpp"
#include "custom_perception/srv/process_scans.hpp"
#include "custom_perception/srv/validate_pipeline.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

class ProcessingServer : public rclcpp::Node
{
  using Service = custom_perception::srv::ProcessScans;
  using Validation = custom_perception::srv::ValidatePipeline;
  using Stage = custom_perception::ProcessingStage;
public:
  ProcessingServer()
  : Node("scan_processing_server"), loader_("custom_perception", "custom_perception::ProcessingStage")
  {
    progress_ = create_publisher<std_msgs::msg::String>("processing_progress", 10);
    service_ = create_service<Service>(
      "process_scans", [this](const std::shared_ptr<Service::Request> request,
        std::shared_ptr<Service::Response> response) {process(*request, *response);});
    validation_service_ = create_service<Validation>(
      "validate_pipeline", [this](const std::shared_ptr<Validation::Request> request,
        std::shared_ptr<Validation::Response> response) {
        try {
          load_pipeline(request->pipeline_yaml);
          response->status = true;
          response->message = "Pipeline stages are compatible";
        } catch (const std::exception & error) {
          response->status = false;
          response->message = error.what();
        }
      });
  }
private:
  std::vector<std::shared_ptr<Stage>> load_pipeline(const std::string & yaml)
  {
    const YAML::Node pipeline = YAML::Load(yaml);
    if (!pipeline.IsSequence() || pipeline.size() == 0) {
      throw std::invalid_argument("Pipeline must be a non-empty sequence of stages");
    }
    std::vector<std::shared_ptr<Stage>> stages;
    auto kind = custom_perception::DataKind::cloud;
    for (const auto & spec : pipeline) {
      if (!spec.IsMap() || !spec["plugin"]) {
        throw std::invalid_argument("Each stage must name a plugin");
      }
      auto stage = loader_.createSharedInstance(spec["plugin"].as<std::string>());
      if (!stage->accepts_input(kind)) {
        throw std::invalid_argument("Pipeline has incompatible stage input and output types");
      }
      stage->validate(spec["options"]);
      kind = stage->output_kind();
      stages.push_back(stage);
    }
    if (kind != custom_perception::DataKind::mesh || !stages.back()->validates_mesh()) {
      throw std::invalid_argument("Pipeline must end with mesh validation");
    }
    return stages;
  }
  void process(const Service::Request & request, Service::Response & response)
  {
    response.status = false;
    std::string phase = "validating the processing request";
    try {
      if (request.point_clouds.empty() || request.target_frame.empty() ||
        request.output_directory.empty() ||
        request.transforms.size() != request.point_clouds.size())
      {
        throw std::invalid_argument("Invalid clouds, transforms, target frame or output directory");
      }
      phase = "loading the processing pipeline";
      const auto stages = load_pipeline(request.pipeline_yaml);
      const YAML::Node pipeline = YAML::Load(request.pipeline_yaml);
      custom_perception::ProcessingData data;
      data.output_directory = request.output_directory;
      phase = "creating the output directory";
      std::filesystem::create_directories(data.output_directory);
      for (size_t i = 0; i < request.point_clouds.size(); ++i) {
        phase = "transforming input cloud " + std::to_string(i + 1);
        const auto & cloud = request.point_clouds[i];
        const auto & transform = request.transforms[i];
        if (transform.header.frame_id != request.target_frame ||
          transform.child_frame_id != cloud.header.frame_id)
        {
          throw std::invalid_argument("Capture transform frames do not match the cloud and target");
        }
        sensor_msgs::msg::PointCloud2 aligned;
        if (cloud.header.frame_id == request.target_frame) {
          aligned = cloud;
        } else {
          tf2::doTransform(cloud, aligned, transform);
        }
        phase = "converting input cloud " + std::to_string(i + 1);
        pcl::PointCloud<pcl::PointXYZ> points;
        pcl::fromROSMsg(aligned, points);
        phase = "fusing input cloud " + std::to_string(i + 1);
        *data.cloud += points;
      }
      phase = "saving the fused raw cloud";
      if (data.cloud->empty()) {throw std::runtime_error("Fused cloud is empty");}
      if (pcl::io::savePCDFileBinary((data.output_directory / "fused_raw.pcd").string(),
        *data.cloud) != 0)
      {
        throw std::runtime_error("Failed to save fused raw cloud");
      }
      phase = "saving processing metadata";
      std::ofstream metadata(data.output_directory / "processing.yaml");
      YAML::Node metadata_document;
      metadata_document["target_frame"] = request.target_frame;
      metadata_document["pipeline"] = pipeline;
      metadata << metadata_document;
      if (!metadata) {throw std::runtime_error("Failed to save processing metadata");}
      for (size_t i = 0; i < stages.size(); ++i) {
        std_msgs::msg::String update;
        update.data = pipeline[i]["plugin"].as<std::string>();
        phase = "stage " + std::to_string(i + 1) + " (" + update.data + ")";
        RCLCPP_INFO(get_logger(), "Starting %s", phase.c_str());
        progress_->publish(update);
        stages[i]->run(data, pipeline[i]["options"], "stage_" + std::to_string(i + 1));
        data.current_kind = stages[i]->output_kind();
      }
      phase = "checking mesh validation";
      if (!data.mesh_validation_performed) {
        throw std::runtime_error("Pipeline did not validate the mesh");
      }
      response.mesh_is_closed = data.mesh_is_closed;
      response.status = true;
      response.message = "Processing completed";
    } catch (const std::exception & error) {
      response.message = "Processing failed during " + phase + ": " + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response.message.c_str());
    }
  }
  pluginlib::ClassLoader<Stage> loader_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr progress_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::Service<Validation>::SharedPtr validation_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ProcessingServer>());
  rclcpp::shutdown();
  return 0;
}
