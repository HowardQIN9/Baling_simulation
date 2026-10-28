// Display-only cylinder geometry. Never creates links/joints/collisions or
// applies forces. Fixed-length barrels and small overlapping rod sections avoid
// unsupported runtime visual scaling in Gazebo Harmonic's RenderUtil.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <gz/common/Console.hh>
#include <gz/math/Quaternion.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double_v.pb.h>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Material.hh>
#include <sdf/Visual.hh>

namespace bale_sim {
class LoaderCylinderVisuals final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  struct Cylinder {
    gz::sim::Entity base, tip, barrel;
    gz::math::Vector3d a,b;
    double barrelLength;
    std::vector<gz::sim::Entity> rods;
  };
  std::vector<Cylinder> cylinders;
  double sectionLength=.05, publishElapsed=0;
  int sectionCount=48;
  gz::transport::Node node;
  gz::transport::Node::Publisher diagnostics;
  bool warned=false;

  gz::sim::Entity Visual(gz::sim::SdfEntityCreator &creator,
      gz::sim::Entity parent,const std::string &name,double radius,
      double length,const gz::math::Color &color) {
    sdf::Cylinder shape;shape.SetRadius(radius);shape.SetLength(length);
    sdf::Geometry geometry;geometry.SetType(sdf::GeometryType::CYLINDER);
    geometry.SetCylinderShape(shape);
    sdf::Material material;material.SetAmbient(color);material.SetDiffuse(color);
    sdf::Visual visual;visual.SetName(name);visual.SetGeom(geometry);
    visual.SetMaterial(material);visual.SetCastShadows(true);
    auto entity=creator.CreateEntities(&visual);
    creator.SetParent(entity,parent);
    return entity;
  }

  public: void Configure(const gz::sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm,gz::sim::EventManager &events) override {
    sectionLength=sdf->Get<double>("rod_section_length",.05).first;
    sectionCount=sdf->Get<int>("rod_section_count",48).first;
    if (!(sectionLength>0 && std::isfinite(sectionLength) && sectionCount>0 && sectionCount<200)) {
      gzerr << "Invalid cylinder display section configuration\n";return;
    }
    gz::sim::Model model(entity);
    gz::sim::SdfEntityCreator creator(ecm,events);
    auto cfg=sdf->FindElement("cylinder");
    for (;cfg;cfg=cfg->GetNextElement("cylinder")) {
      auto base=model.LinkByName(ecm,cfg->Get<std::string>("base_link"));
      auto tip=model.LinkByName(ecm,cfg->Get<std::string>("rod_link"));
      const double length=cfg->Get<double>("barrel_length");
      const double radius=cfg->Get<double>("barrel_radius");
      const double rodRadius=cfg->Get<double>("rod_radius");
      if (base==gz::sim::kNullEntity || tip==gz::sim::kNullEntity ||
          !(length>0 && radius>rodRadius && rodRadius>0)) {
        gzerr << "Invalid cylinder visual pins or dimensions\n";return;
      }
      for (int side : {-1,1}) {
        Cylinder c;
        c.base=base;c.tip=tip;c.barrelLength=length;
        c.a=cfg->Get<gz::math::Vector3d>("base_pin");
        c.b=cfg->Get<gz::math::Vector3d>("rod_pin");
        c.a.Y(side*cfg->Get<double>("half_spacing"));
        c.b.Y(side*cfg->Get<double>("half_spacing"));
        const std::string prefix="loader_cylinder_"+cfg->Get<std::string>("name")+"_"+std::to_string(side);
        c.barrel=Visual(creator,base,prefix+"_barrel",radius,length,{.65,.05,.05,1});
        for (int i=0;i<sectionCount;++i)
          c.rods.push_back(Visual(creator,base,prefix+"_rod_"+std::to_string(i),rodRadius,sectionLength,{.65,.68,.72,1}));
        cylinders.push_back(c);
      }
    }
    diagnostics=node.Advertise<gz::msgs::Double_V>("/tractor/loader/geometry/state");
    gzmsg << "Loader cylinders: measured pins/barrels, visual-only; no hydraulic stroke or MSL constraint\n";
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &info,
      gz::sim::EntityComponentManager &ecm) override {
    if (cylinders.empty())return;
    gz::msgs::Double_V report;
    report.add_data(std::chrono::duration<double>(info.simTime).count());
    for (const auto &c:cylinders) {
      const auto basePose=gz::sim::worldPose(c.base,ecm);
      const auto tipPose=gz::sim::worldPose(c.tip,ecm);
      const auto end=basePose.Rot().RotateVectorReverse(
          tipPose.Pos()+tipPose.Rot().RotateVector(c.b)-basePose.Pos());
      const auto delta=end-c.a;
      const double distance=delta.Length();
      if (!(distance>1e-8 && std::isfinite(distance)))continue;
      const auto direction=delta/distance;
      gz::math::Quaterniond rotation;
      rotation.SetFrom2Axes(gz::math::Vector3d::UnitZ,direction);
      auto set=[&](gz::sim::Entity entity,const gz::math::Vector3d &center) {
        ecm.SetComponentData<gz::sim::components::Pose>(entity,gz::math::Pose3d(center,rotation));
        ecm.SetChanged(entity,gz::sim::components::Pose::typeId,gz::sim::ComponentState::PeriodicChange);
      };
      set(c.barrel,c.a+direction*(c.barrelLength*.5));
      const double exposed=std::max(0.,distance-c.barrelLength);
      if ((distance<c.barrelLength || exposed>sectionCount*sectionLength) && !warned) {
        gzwarn << "Cylinder visual outside display envelope; existing joint limits are uncalibrated, no physical stroke limit was inferred\n";
        warned=true;
      }
      for (int i=0;i<sectionCount;++i) {
        // Unneeded sections stay inside the opaque barrel. The last visible
        // section overlaps its neighbor so the visible rod end stays on its pin.
        double along=c.barrelLength*.5;
        if (i*sectionLength<exposed)
          along=c.barrelLength+std::min((i+.5)*sectionLength,exposed-sectionLength*.5);
        set(c.rods[i],c.a+direction*along);
      }
      report.add_data(distance);report.add_data(exposed);
      report.add_data(distance<c.barrelLength?1.:0.);
    }
    publishElapsed+=std::chrono::duration<double>(info.dt).count();
    if (publishElapsed>=.05 && diagnostics.Valid()) {
      diagnostics.Publish(report);publishElapsed=0;
    }
  }
};
}
GZ_ADD_PLUGIN(bale_sim::LoaderCylinderVisuals,gz::sim::System,
  bale_sim::LoaderCylinderVisuals::ISystemConfigure,
  bale_sim::LoaderCylinderVisuals::ISystemPreUpdate)
