#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>
#include <gz/math/Vector3.hh>
#include <gz/math/Quaternion.hh>

namespace spear_handling
{
using Vec = gz::math::Vector3d;

struct MaterialParameters
{
  int samples = 32;
  double transverseStiffness = 100000.; // N/m displacement per m embedded shaft
  double transverseDamping = 3000.;    // N/(m/s) per m embedded shaft
  double bearingLimit = 5000.;        // N per m embedded shaft, both directions
  double axialStiffness = 10000.;
  double axialDamping = 200.;
  double confinement = 100.;          // N per m: unresolved radial compression
  double friction = .3;
  double withdrawalFriction = .3;
  double cuttingForce = 20.;          // N per shaft, only advancing into new material
  double cuttingVelocityScale = 0.;  // m/s, zero retains the original law
  void Validate() const
  {
    if(samples<4 || samples>256) throw std::invalid_argument("Invalid material sample count");
    for(double v:{transverseStiffness,bearingLimit,axialStiffness})
      if(!std::isfinite(v) || v<=0) throw std::invalid_argument("Invalid material stiffness/capacity");
    for(double v:{transverseDamping,axialDamping,confinement,friction,withdrawalFriction,cuttingForce,cuttingVelocityScale})
      if(!std::isfinite(v) || v<0) throw std::invalid_argument("Invalid material damping/friction");
  }
};

inline bool Clip(const Vec &origin, const Vec &axis, const Vec &half,
                 double &lo, double &hi)
{
  for (int j=0; j<3; ++j)
  {
    if (std::abs(axis[j]) < 1e-10)
    {
      if (std::abs(origin[j]) > half[j]) return false;
    }
    else
    {
      double a=(-half[j]-origin[j])/axis[j], b=(half[j]-origin[j])/axis[j];
      if (a>b) std::swap(a,b);
      lo=std::max(lo,a); hi=std::min(hi,b);
    }
  }
  return hi>lo;
}

struct MaterialNode
{
  double coordinate=0, slip=0;
  Vec anchor=Vec::Zero;
  // Permanent outward crushing of individual passage walls. Unlike translating
  // the passage center, this leaves previously opened space free of traction.
  std::array<double,16> clearance{};
  bool entered=false;
};

struct AppliedForce { Vec point, force; };
struct MaterialResult
{
  std::vector<AppliedForce> forces;
  double overlap=0, axialDrag=0, dampingPowerProxy=0;
  double normalLoad=0, signedAxial=0, cuttingDrag=0;
  int wallContacts=0;
  int active=0, yielded=0;
};

// A finite shaft moving through a local elastic/plastic material foundation.
// Anchors are created where the shaft actually enters, not at pre-cut holes.
// All coordinates and velocities passed here are in the bale frame.
class EmbeddedSpear
{
  Vec referenceOrigin=Vec::Zero, referenceAxis=Vec::UnitX;
  Vec referenceU=Vec::UnitY, referenceV=Vec::UnitZ;
  double cell=0, maxTip=0;
  std::vector<MaterialNode> nodes;
 public:
  void Reset() { nodes.clear(); }

  MaterialResult Step(const MaterialParameters &p, const Vec &origin,
      const Vec &axis, double length, const Vec &half, double dt,
      const std::function<Vec(const Vec &)> &relativeVelocity)
  {
    MaterialResult out;
    double lo=0, hi=length;
    if (!Clip(origin,axis,half,lo,hi) || hi-lo<1e-8)
    {
      Reset(); // Fully withdrawn: no residual force or attachment.
      return out;
    }
    out.overlap=hi-lo;
    if (nodes.empty())
    {
      referenceOrigin=origin; referenceAxis=axis;
      referenceU=referenceAxis.Cross(std::abs(referenceAxis.Z())<.9 ? Vec::UnitZ : Vec::UnitY).Normalized();
      referenceV=referenceAxis.Cross(referenceU);
      // Material slabs cover the entire box projection, not just the initial
      // ray chord, so a subsequent change in alignment cannot leave the grid.
      const double extent=std::abs(axis.X())*half.X()+std::abs(axis.Y())*half.Y()+std::abs(axis.Z())*half.Z();
      const double center=-origin.Dot(axis);
      const double entry=center-extent, exit=center+extent;
      cell=(exit-entry)/p.samples;
      maxTip=lo;
      for (int i=0; i<p.samples; ++i) {
        MaterialNode node;
        node.coordinate=entry+(i+.5)*cell;
        nodes.push_back(node);
      }
    }
    const double projection=axis.Dot(referenceAxis);
    const double root=(origin-referenceOrigin).Dot(referenceAxis);
    // Transport the circular cross-section without using shaft spin. This is
    // the slender-foundation approximation; anchors stay in the bale frame.
    gz::math::Quaterniond rotation;
    rotation.SetFrom2Axes(referenceAxis,axis);
    const Vec u=rotation.RotateVector(referenceU), v=rotation.RotateVector(referenceV);
    std::array<Vec,16> normals;
    constexpr double pi=3.14159265358979323846;
    constexpr double quadrature=4./16.;
    // The 16 unilateral walls sum to the original small-displacement stiffness.
    // Bound each wall so any combination still respects the resultant bearing
    // cap: max norm of a half-circle sum is 1/sin(pi/16).
    const double wallLimit=p.bearingLimit*std::sin(pi/16.)/quadrature;
    for(unsigned j=0;j<normals.size();++j)
      normals[j]=u*std::cos(2*pi*j/normals.size())+v*std::sin(2*pi*j/normals.size());
    const bool perpendicular=std::abs(projection)<1e-12;
    const int perpendicularIndex=std::clamp(int(std::floor(
        (root-(nodes.front().coordinate-cell*.5))/cell)),0,int(nodes.size())-1);
    for (unsigned index=0;index<nodes.size();++index)
    {
      auto &n=nodes[index];
      double a=lo,b=hi;
      const double lower=n.coordinate-cell*.5, upper=n.coordinate+cell*.5;
      if(perpendicular) {
        // A perpendicular shaft lies in one material slab. Half-open bounds
        // assign it once; do not clear contact history on an angle threshold.
        if(int(index)!=perpendicularIndex) { n.slip=0; continue; }
      } else {
        double first=(lower-root)/projection, last=(upper-root)/projection;
        if(first>last) std::swap(first,last);
        a=std::max(lo,first); b=std::min(hi,last);
        if(b<=a) { n.slip=0; continue; }
      }
      const double weight=b-a;
      // The material cell is sampled at the midpoint of its covered interval.
      // Its anchor starts at the current passage, so virgin material carries
      // no pre-existing transverse spring strain.
      const Vec initial=origin+axis*(.5*(a+b));
      if (!n.entered) { n.anchor=initial; n.entered=true; }
      const double s=std::clamp((n.anchor-origin).Dot(axis),a,b);
      const Vec point=origin+axis*s;
      Vec error=point-n.anchor;
      error-=axis*error.Dot(axis);
      const Vec velocity=relativeVelocity(point);
      const double axialSpeed=velocity.Dot(axis);
      const Vec transverseVelocity=velocity-axis*axialSpeed;
      Vec bearing=Vec::Zero;
      double normalLoad=0.;
      bool yielded=false;
      for(unsigned j=0;j<normals.size();++j) {
        const double displacement=error.Dot(normals[j]);
        const double plastic=std::max(0.,displacement-wallLimit/p.transverseStiffness);
        if(plastic>n.clearance[j]) { n.clearance[j]=plastic; yielded=true; }
        const double compression=displacement-n.clearance[j];
        if(compression<0.) continue; // Open gap: neither spring nor damper adhesion.
        const double normalSpeed=transverseVelocity.Dot(normals[j]);
        const double normal=std::clamp(p.transverseStiffness*compression+
                                      p.transverseDamping*normalSpeed,0.,wallLimit)*weight*quadrature;
        bearing+=normals[j]*normal;
        normalLoad+=normal;
        if(normal>0.) {
          ++out.wallContacts;
          out.dampingPowerProxy+=p.transverseDamping*weight*quadrature*normalSpeed*normalSpeed;
        }
      }
      if(yielded) ++out.yielded;
      // Axial bristle friction supports static load below a Coulomb limit;
      // sliding yields continuously instead of an attached/detached switch.
      n.slip+=axialSpeed*dt;
      const double trial=(p.axialStiffness*n.slip+p.axialDamping*axialSpeed)*weight;
      // Use attempted slip direction, including static bristle loading at rest.
      // Friction uses compressive wall loads, not a signed resultant or an
      // artificial spring pulling across crushed space.
      const double mu=trial<0 ? p.withdrawalFriction : p.friction;
      const double frictionLimit=mu*(p.confinement*weight+normalLoad);
      const double drag=std::clamp(trial,-frictionLimit,frictionLimit);
      if (std::abs(trial)>frictionLimit)
        n.slip=(drag/weight-p.axialDamping*axialSpeed)/p.axialStiffness;
      out.forces.push_back({point,bearing+axis*drag});
      out.axialDrag+=std::abs(drag);
      out.signedAxial+=drag;
      out.normalLoad+=normalLoad;
      ++out.active;
    }
    const double tip=(origin+axis*length-referenceOrigin).Dot(referenceAxis);
    const Vec tipPoint=origin+axis*hi;
    if (hi>=length-1e-8 && tip>maxTip+1e-7)
    {
      const double advanceSpeed=relativeVelocity(tipPoint).Dot(axis);
      if(advanceSpeed>0)
      {
        const double scale=p.cuttingVelocityScale>0 ?
            std::tanh(advanceSpeed/p.cuttingVelocityScale) : 1.;
        const double cut=p.cuttingForce*std::min(1.,out.overlap/.02)*scale;
        out.forces.push_back({tipPoint,axis*cut});
        out.axialDrag+=cut;
        out.signedAxial+=cut;
        out.cuttingDrag+=cut;
      }
    }
    maxTip=std::max(maxTip,tip);
    return out;
  }
};
}
