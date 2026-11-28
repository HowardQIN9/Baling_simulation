// Native support contact plus finite, yielding spear/material interaction.
// No attachment joints, pose commands, or insertion-success switches.
#include "EmbeddedSpear.hh"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/physics/Events.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/sim/components/Model.hh>

namespace spear_handling {
class SpearContact final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate {
  enum Kind {Other, Bale, Spear, Ground};
  std::map<gz::sim::Entity,Kind> kinds;
  gz::common::ConnectionPtr connection;
  gz::transport::Node node;
  gz::transport::Node::Publisher pub;
  gz::transport::Node::Publisher posePub;
  gz::transport::Node::Publisher groundPub;
  gz::sim::Entity measuredBaleCollision=gz::sim::kNullEntity;
  std::ofstream forceSteps, contactPoints;
  std::map<std::string, gz::sim::Entity> measuredEntities;
  double bg=.4,bs=.3,bb=.4,depth=1.2192,length=1.,rootX=.1,rootZ=.15;
  double baleLength=2.4384,baleHeight=.9144,spacing=.5666667;
  double stiffness=100.,viscous=30.,forceCap=200.;
  bool resistance=false;
  bool entitiesDiscovered=false;
  bool material=false;
  MaterialParameters materialParameters;
  std::map<gz::sim::Entity,std::vector<EmbeddedSpear>> passages;
  std::map<gz::sim::Entity,gz::transport::Node::Publisher> materialPubs;
  std::map<gz::sim::Entity,std::vector<double>> materialStates;
  double previousTime=-1;
  int count=4;
  gz::sim::Entity carrier=gz::sim::kNullEntity;
  std::vector<gz::sim::Entity> bales;
  double drag=0,elapsed=0,telemetryPeriod=.05;
  unsigned long contacts[3]{};
  public: void Configure(const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &sdf,
    gz::sim::EntityComponentManager &,gz::sim::EventManager &events) override {
    bg=sdf->Get<double>("bale_ground"); bs=sdf->Get<double>("bale_spear");
    bb=sdf->Get<double>("bale_bale"); depth=sdf->Get<double>("bale_depth");
    baleLength=sdf->Get<double>("bale_length"); baleHeight=sdf->Get<double>("bale_height");
    length=sdf->Get<double>("spear_length"); rootX=sdf->Get<double>("root_x");
    rootZ=sdf->Get<double>("root_z"); count=sdf->Get<int>("count");
    spacing=sdf->Get<double>("spacing"); resistance=sdf->Get<bool>("resistance");
    stiffness=sdf->Get<double>("resistance_stiffness");
    viscous=sdf->Get<double>("resistance_viscous"); forceCap=sdf->Get<double>("resistance_cap");
    material=sdf->Get<bool>("material",false).first;
    if (sdf->Get<bool>("feedback_v1_telemetry", false).first) {
      telemetryPeriod = .02;
      groundPub=node.Advertise<gz::msgs::Double_V>("/feedback_v1/ground_force");
    }
    const auto forceLog=sdf->Get<std::string>("feedback_v1_force_log", "").first;
    if(!forceLog.empty()) {
      forceSteps.open(forceLog+"/force_steps.csv");
      contactPoints.open(forceLog+"/contact_points.csv");
      if(!forceSteps || !contactPoints)
        throw std::runtime_error("Cannot open feedback force logs in "+forceLog);
      forceSteps << std::setprecision(15)
          << "time_s,bale_x_m,bale_vx_m_s,material_fx_n,material_fy_n,material_fz_n,"
             "axial_n,cutting_n,wall_normal_n,overlap_m\n";
      contactPoints << std::setprecision(15)
          << "time_s,collision_1,collision_2,bale_is_1,kind,px_m,py_m,pz_m,"
             "body1_fx_n,body1_fy_n,body1_fz_n,body2_fx_n,body2_fy_n,body2_fz_n\n";
    }
    if(material) {
      materialParameters.samples=sdf->Get<int>("material_samples");
      materialParameters.transverseStiffness=sdf->Get<double>("material_transverse_stiffness");
      materialParameters.transverseDamping=sdf->Get<double>("material_transverse_damping");
      materialParameters.bearingLimit=sdf->Get<double>("material_bearing_limit_per_m");
      materialParameters.axialStiffness=sdf->Get<double>("material_axial_stiffness");
      materialParameters.axialDamping=sdf->Get<double>("material_axial_damping");
      materialParameters.confinement=sdf->Get<double>("material_confinement_per_m");
      materialParameters.cuttingForce=sdf->Get<double>("material_cutting_force");
      materialParameters.cuttingVelocityScale=sdf->Get<double>("phase16_cutting_v0_m_s", 0.).first;
      materialParameters.friction=bs;
      materialParameters.withdrawalFriction=sdf->Get<double>("material_withdrawal_friction",bs).first;
      materialParameters.Validate();
    }
    pub=node.Advertise<gz::msgs::Double_V>("/spear/contact/state");
    posePub=node.Advertise<gz::msgs::Pose_V>("/spear/world_poses");
    connection=events.Connect<gz::sim::events::CollectContactSurfaceProperties>(
      [this](const gz::sim::Entity &a,const gz::sim::Entity &b,
        const gz::math::Vector3d &,const std::optional<gz::math::Vector3d>,
        const std::optional<gz::math::Vector3d>,const std::optional<double>,
        const size_t, auto &params) {
        auto ka=kinds.count(a)?kinds.at(a):Other;
        auto kb=kinds.count(b)?kinds.at(b):Other;
        double mu=-1; int index=-1;
        if(ka==Bale && kb==Bale) {mu=bb;index=2;}
        else if((ka==Bale && kb==Spear)||(kb==Bale && ka==Spear)) {mu=bs;index=1;}
        else if((ka==Bale && kb==Ground)||(kb==Bale && ka==Ground)) {mu=bg;index=0;}
        if(index>=0) {
          params.frictionCoeff=mu; params.secondaryFrictionCoeff=mu;
          ++contacts[index];
        }
      });
    gzmsg << "SpearContact: pair coefficients ground=" << bg << " spear=" << bs
          << " bale=" << bb << "; resistance=" << resistance << "\n";
  }
  public: void PreUpdate(const gz::sim::UpdateInfo &info,
                         gz::sim::EntityComponentManager &ecm) override {
    if(info.paused) return;
    ecm.Each<gz::sim::components::Collision,gz::sim::components::Name>(
      [this,&ecm](const gz::sim::Entity &e,const auto *,const auto *name){
        if(kinds.count(e)) return true;
        auto full=gz::sim::scopedName(e,ecm,"::");
        Kind k=Other;
        if(full.find("::bale_")!=std::string::npos) k=Bale;
        else if(full.find("::ground::")!=std::string::npos) k=Ground;
        else if(name->Data().find("spear_")==0) k=Spear;
        kinds[e]=k;
        if(k!=Other) ecm.CreateComponent(e,gz::sim::components::EnableContactSurfaceCustomization(true));
        if(groundPub && name->Data()=="bale_body" &&
            full.find("::bale_1::")!=std::string::npos) {
          measuredBaleCollision=e;
          if(!ecm.Component<gz::sim::components::ContactSensorData>(e))
            ecm.CreateComponent(e,gz::sim::components::ContactSensorData());
        }
        return true;
      });
    if(!entitiesDiscovered) {
      ecm.Each<gz::sim::components::Link,gz::sim::components::Name>(
        [this,&ecm](const gz::sim::Entity &e,const auto *,const auto *name){
          if(name->Data()=="attachment_carrier") carrier=e;
          if(name->Data()=="attachment_carrier") measuredEntities["attachment_carrier"]=e;
          if(name->Data()=="bale_link") bales.push_back(e);
          if(name->Data()=="bale_link") {
            const auto *parent=ecm.Component<gz::sim::components::ParentEntity>(e);
            if(parent) {
              const auto *modelName=ecm.Component<gz::sim::components::Name>(parent->Data());
              if(modelName) {
                measuredEntities[modelName->Data()]=e;
                materialPubs[e]=node.Advertise<gz::msgs::Double_V>(
                    "/spear/material/"+modelName->Data());
              }
            }
          }
          if(name->Data()=="attachment_carrier" || name->Data()=="bale_link")
            gz::sim::Link(e).EnableVelocityChecks(ecm);
          return true;
        });
      ecm.Each<gz::sim::components::Model,gz::sim::components::Name>(
        [this](const gz::sim::Entity &e,const auto *,const auto *name){
          if(name->Data()=="simple_tractor") measuredEntities[name->Data()]=e;
          return true;
        });
      entitiesDiscovered=true;
    }
    drag=0;
    const double now=std::chrono::duration<double>(info.simTime).count();
    if(now<previousTime) passages.clear();
    previousTime=now;
    if(material && carrier!=gz::sim::kNullEntity) {
      ApplyMaterial(std::chrono::duration<double>(info.dt).count(),ecm);
      return;
    }
    if(!resistance || carrier==gz::sim::kNullEntity) return;
    gz::sim::Link tool(carrier);
    auto cp=tool.WorldPose(ecm); if(!cp) return;
    auto axis=cp->Rot().RotateVector(gz::math::Vector3d::UnitX);
    for(auto e:bales) {
      gz::sim::Link bale(e); auto bp=bale.WorldPose(ecm); if(!bp) continue;
      for(int i=0;i<count;++i) {
        gz::math::Vector3d local(rootX,(i-(count-1)*.5)*spacing,rootZ);
        auto origin=cp->Pos()+cp->Rot().RotateVector(local);
        auto o=bp->Rot().RotateVectorReverse(origin-bp->Pos());
        auto a=bp->Rot().RotateVectorReverse(axis);
        // Clip the actual finite spear segment against the visual bale volume.
        double lo=0,hi=length;
        const double half[3]={depth*.5,baleLength*.5,baleHeight*.5};
        bool hit=true;
        for(int j=0;j<3;++j) {
          if(std::abs(a[j])<1e-8) {if(std::abs(o[j])>half[j]) hit=false;}
          else {
            double u=(-half[j]-o[j])/a[j],v=(half[j]-o[j])/a[j];
            if(u>v) std::swap(u,v);
            lo=std::max(lo,u); hi=std::min(hi,v);
          }
        }
        if(!hit || hi<=lo) continue;
        auto point=origin+axis*((lo+hi)*.5);
        auto tv=tool.WorldLinearVelocity(ecm,cp->Rot().RotateVectorReverse(point-cp->Pos()));
        auto bv=bale.WorldLinearVelocity(ecm,bp->Rot().RotateVectorReverse(point-bp->Pos()));
        if(!tv || !bv) continue;
        double speed=(*tv-*bv).Dot(axis);
        if(std::abs(speed)<1e-5) continue;
        double force=std::min(forceCap,stiffness*(hi-lo)+viscous*std::abs(speed));
        auto f=axis*std::copysign(force,speed);
        // Dissipative drag: F dot relative velocity <= 0; both bodies receive
        // the reaction at the same world point, preserving net force/moment.
        bale.AddWorldWrench(ecm,f,(point-bp->Pos()).Cross(f));
        tool.AddWorldWrench(ecm,-f,(point-cp->Pos()).Cross(-f));
        drag+=force;
      }
    }
  }
  private: void ApplyMaterial(double dt,gz::sim::EntityComponentManager &ecm) {
    if(dt<=0) return;
    gz::sim::Link tool(carrier);
    auto cp=tool.WorldPose(ecm);
    if(!cp || !tool.WorldLinearVelocity(ecm) || !tool.WorldAngularVelocity(ecm)) return;
    const auto axisWorld=cp->Rot().RotateVector(Vec::UnitX);
    Vec toolForce=Vec::Zero,toolTorque=Vec::Zero;
    for(auto entity:bales) {
      gz::sim::Link bale(entity);
      auto bp=bale.WorldPose(ecm);
      if(!bp || !bale.WorldLinearVelocity(ecm) || !bale.WorldAngularVelocity(ecm)) continue;
      auto &shafts=passages[entity];
      if(shafts.empty()) shafts.resize(count);
      Vec force=Vec::Zero,torque=Vec::Zero;
      double overlap=0,axialDrag=0,dissipation=0;
      double normalLoad=0,signedAxial=0,cuttingDrag=0;
      int wallContacts=0;
      int active=0,yielded=0;
      for(int i=0;i<count;++i) {
        const Vec originWorld=cp->Pos()+cp->Rot().RotateVector(
            Vec(rootX,(i-(count-1)*.5)*spacing,rootZ));
        const Vec origin=bp->Rot().RotateVectorReverse(originWorld-bp->Pos());
        const Vec axis=bp->Rot().RotateVectorReverse(axisWorld);
        auto velocity=[&](const Vec &point) {
          const Vec world=bp->Pos()+bp->Rot().RotateVector(point);
          auto tv=tool.WorldLinearVelocity(ecm,cp->Rot().RotateVectorReverse(world-cp->Pos()));
          auto bv=bale.WorldLinearVelocity(ecm,point);
          return bp->Rot().RotateVectorReverse(*tv-*bv);
        };
        auto result=shafts[i].Step(materialParameters,origin,axis,length,
                                  Vec(depth*.5,baleLength*.5,baleHeight*.5),dt,velocity);
        overlap+=result.overlap; axialDrag+=result.axialDrag;
        dissipation+=result.dampingPowerProxy;
        normalLoad+=result.normalLoad; signedAxial+=result.signedAxial;
        cuttingDrag+=result.cuttingDrag; wallContacts+=result.wallContacts;
        active+=result.active; yielded+=result.yielded;
        for(const auto &applied:result.forces) {
          const Vec world=bp->Pos()+bp->Rot().RotateVector(applied.point);
          const Vec f=bp->Rot().RotateVector(applied.force);
          force+=f; torque+=(world-bp->Pos()).Cross(f);
          // Same world application point on both bodies: balanced force and
          // moment even though the implement center of mass is offset.
          toolForce-=f; toolTorque+=(world-cp->Pos()).Cross(-f);
        }
      }
      bale.AddWorldWrench(ecm,force,torque);
      materialStates[entity]={double(entity),overlap,force.X(),force.Y(),force.Z(),
          torque.X(),torque.Y(),torque.Z(),double(active),double(yielded),axialDrag,dissipation,
          signedAxial,normalLoad,double(wallContacts),cuttingDrag};
      drag+=axialDrag;
    }
    tool.AddWorldWrench(ecm,toolForce,toolTorque);
  }
  public: void PostUpdate(const gz::sim::UpdateInfo &info,
                          const gz::sim::EntityComponentManager &ecm) override {
    if(info.paused) return;
    if(forceSteps.is_open()) LogBaleForces(std::chrono::duration<double>(info.simTime).count(),ecm);
    elapsed+=std::chrono::duration<double>(info.dt).count();
    if(elapsed<telemetryPeriod && (!groundPub || elapsed+1e-9<telemetryPeriod)) return;
    elapsed=0;
    gz::msgs::Double_V m;
    for(double v:{std::chrono::duration<double>(info.simTime).count(),
        double(contacts[0]),double(contacts[1]),double(contacts[2]),drag,bg,bs,bb}) m.add_data(v);
    pub.Publish(m);
    if(groundPub && measuredBaleCollision!=gz::sim::kNullEntity) {
      Vec groundForce=Vec::Zero;
      if(const auto *data=ecm.Component<gz::sim::components::ContactSensorData>(measuredBaleCollision)) {
        for(const auto &contact:data->Data().contact()) {
          const auto other=contact.collision1().id()==measuredBaleCollision ?
              contact.collision2().id() : contact.collision1().id();
          if(!kinds.count(other) || kinds.at(other)!=Ground) continue;
          for(const auto &wrench:contact.wrench()) {
            const auto &f=contact.collision1().id()==measuredBaleCollision ?
                wrench.body_1_wrench().force() : wrench.body_2_wrench().force();
            groundForce+=Vec(f.x(),f.y(),f.z());
          }
        }
      }
      gz::msgs::Double_V load;
      load.add_data(std::chrono::duration<double>(info.simTime).count());
      load.add_data(std::abs(groundForce.Z()));
      load.add_data(groundForce.X());
      load.add_data(groundForce.Y());
      groundPub.Publish(load);
    }
    for(const auto &[entity,values]:materialStates) {
      gz::msgs::Double_V state;
      state.add_data(std::chrono::duration<double>(info.simTime).count());
      for(double v:values) state.add_data(v);
      materialPubs.at(entity).Publish(state);
    }
    // Pose_V from the scene mixes model-world and link-parent poses. Export
    // explicit world poses from one simulation update for experimental control.
    gz::msgs::Pose_V poses;
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    poses.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
    poses.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
    for(const auto &[name,entity]:measuredEntities) {
      const auto wp=gz::sim::worldPose(entity,ecm);
      auto *p=poses.add_pose(); p->set_name(name); p->set_id(entity);
      p->mutable_position()->set_x(wp.Pos().X());
      p->mutable_position()->set_y(wp.Pos().Y());
      p->mutable_position()->set_z(wp.Pos().Z());
      p->mutable_orientation()->set_w(wp.Rot().W());
      p->mutable_orientation()->set_x(wp.Rot().X());
      p->mutable_orientation()->set_y(wp.Rot().Y());
      p->mutable_orientation()->set_z(wp.Rot().Z());
    }
    posePub.Publish(poses);
  }

  private: void LogBaleForces(double now, const gz::sim::EntityComponentManager &ecm) {
    const auto baleEntity=measuredEntities.find("bale_1");
    if(baleEntity==measuredEntities.end()) return;
    const gz::sim::Link bale(baleEntity->second);
    const auto pose=bale.WorldPose(ecm);
    const auto velocity=bale.WorldLinearVelocity(ecm);
    if(!pose || !velocity) return;
    const auto entry=materialStates.find(baleEntity->second);
    forceSteps << now << ',' << pose->Pos().X() << ',' << velocity->X();
    if(entry==materialStates.end())
      forceSteps << ",0,0,0,0,0,0,0\n";
    else {
      const auto &values=entry->second;
      // The transport packet prepends sim time to this vector.
      for(const auto index:{2,3,4,12,15,13,1}) forceSteps << ',' << values.at(index);
      forceSteps << '\n';
    }
    const auto *data=ecm.Component<gz::sim::components::ContactSensorData>(measuredBaleCollision);
    if(!data) return;
    for(const auto &contact:data->Data().contact()) {
      const auto first=contact.collision1().id(), second=contact.collision2().id();
      const bool baleIsFirst=first==measuredBaleCollision;
      const auto other=baleIsFirst ? second : first;
      const auto kind=kinds.find(other);
      const char *label=kind==kinds.end() ? "other" :
          kind->second==Ground ? "ground" : kind->second==Spear ? "shaft" : "other";
      const auto firstName=gz::sim::scopedName(first,ecm,"::");
      const auto secondName=gz::sim::scopedName(second,ecm,"::");
      for(int i=0;i<contact.wrench_size();++i) {
        const auto &wrench=contact.wrench(i);
        const auto point=i<contact.position_size() ? contact.position(i) : gz::msgs::Vector3d{};
        contactPoints << now << ',' << firstName << ',' << secondName << ','
                      << baleIsFirst << ',' << label << ',' << point.x() << ',' << point.y() << ','
                      << point.z();
        for(const auto *force:{&wrench.body_1_wrench().force(),&wrench.body_2_wrench().force()})
          contactPoints << ',' << force->x() << ',' << force->y() << ',' << force->z();
        contactPoints << '\n';
      }
    }
  }
};
}
GZ_ADD_PLUGIN(spear_handling::SpearContact,gz::sim::System,
  spear_handling::SpearContact::ISystemConfigure,
  spear_handling::SpearContact::ISystemPreUpdate,
  spear_handling::SpearContact::ISystemPostUpdate)
