#include "EmbeddedSpear.hh"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace spear_handling;
void Require(bool ok,const char *message) { if(!ok) throw std::runtime_error(message); }
Vec Total(const MaterialResult &r) { Vec f=Vec::Zero; for(const auto &a:r.forces) f+=a.force; return f; }
MaterialParameters Parameters(int samples=32) {
  MaterialParameters p;
  p.samples=samples; p.transverseStiffness=200000.; p.transverseDamping=4200.;
  p.friction=.4; p.withdrawalFriction=.3; p.cuttingForce=60.; return p;
}
int main() {
  const Vec half(.6096,1.2192,.4572), axis=Vec::UnitX, root(-1,0,0);
  auto still=[](const Vec &){return Vec::Zero;};
  auto reverse=[](const Vec &){return Vec(-.12,0,0);};
  for(int samples:{16,32,64}) {
    auto p=Parameters(samples); EmbeddedSpear m;
    m.Step(p,root,axis,1,half,.001,still);
    auto crushed=m.Step(p,root+Vec(0,0,.10),axis,1,half,.001,still);
    Require(crushed.yielded>0,"Large lateral loading must crush/yield material");
    auto unloaded=m.Step(p,root,axis,1,half,.001,still);
    std::cout << "samples=" << samples << " unloading_force=" << Total(unloaded).Length() << std::endl;
    Require(Total(unloaded).Length()<1e-6,
            "Crushed walls must not pull a shaft back out of its original clear passage");
    auto withdrawing=m.Step(p,root,axis,1,half,.1,reverse);
    Require(std::abs(Total(withdrawing).X())<=p.withdrawalFriction*p.confinement*withdrawing.overlap+1e-6,
            "Unloaded passage must not retain phantom bearing-dependent axial friction");
    auto gap=m.Step(p,root+Vec(0,0,.02),axis,1,half,.001,[](const Vec &){return Vec(0,0,-.01);});
    Require((Total(gap)-axis*Total(gap).Dot(axis)).Length()<1e-6 && gap.normalLoad<1e-6,
            "Open crushed space must have neither normal spring nor damper adhesion");
  }
  double firstWork=-1.;
  for(double dt:{.0005,.001,.002}) {
    auto p=Parameters(); EmbeddedSpear m;
    const Vec direction(std::cos(.08),0,std::sin(.08));
    m.Step(p,root,direction,1,half,dt,still);
    double previous=1e6, work=0.;
    const double speed=.12;
    for(int step=1;step<=int(7./dt);++step) {
      const Vec position=root-direction*(speed*step*dt);
      auto r=m.Step(p,position,direction,1,half,dt,[&](const Vec &){return -direction*speed;});
      const Vec f=Total(r);
      Require(r.overlap<=previous+1e-9,"Finite overlap decreases during aligned withdrawal");
      Require((f-direction*f.Dot(direction)).Length()<1e-7,"Slightly tilted axial withdrawal creates no spurious lateral bearing");
      Require(std::abs(f.Dot(direction))<=p.withdrawalFriction*p.confinement*r.overlap+1e-6,
              "Withdrawal retains the configured Coulomb bound as overlap shrinks");
      Require(r.cuttingDrag==0.,"Backing out must not activate virgin cutting");
      if(previous<1e6) work+=(-f.Dot(direction))*speed*dt;
      previous=r.overlap;
    }
    Require(previous==0.,"Release occurs through geometric exit, not a depth threshold");
    Require(work>0.,"Axial friction dissipates work during withdrawal");
    if(firstWork<0.) firstWork=work;
    Require(std::abs(work-firstWork)<.02*firstWork,"Withdrawal work converges across timesteps");
    std::cout << "dt=" << dt << " axial_withdrawal_work=" << work << '\n';
  }
  // A loaded, genuinely misaligned shaft must still transmit finite bearing;
  // resolving artificial pinning must not remove physically necessary support.
  {
    auto p=Parameters(); EmbeddedSpear m;
    m.Step(p,root,axis,1,half,.001,still);
    const Vec tilted(std::cos(.08),0,std::sin(.08));
    auto r=m.Step(p,root+Vec(0,0,.005),tilted,1,half,.001,reverse);
    const Vec f=Total(r), transverse=f-tilted*f.Dot(tilted);
    Require(transverse.Length()>1.,"Misalignment still generates bearing contact");
    Require(transverse.Length()<=p.bearingLimit*r.overlap+1e-6,"Misalignment cannot exceed bearing capacity");
    Require(r.normalLoad>=transverse.Length()-1e-6,"Compressive normal load includes all wall contacts");
    Require(r.cuttingDrag==0.,"Misaligned backing out has no cutting force");
    // Perpendicular/reversed alignment used to clear the passage at dot<0.1.
    auto cross=m.Step(p,Vec(-.1,0,.2),Vec::UnitY,1,half,.001,still);
    Require(cross.overlap>.1 && Total(cross).Length()>1.,"Alignment changes cannot silently reset material forces");
    auto opposite=m.Step(p,Vec(.5,0,.03),-axis,1,half,.001,still);
    Require(opposite.overlap>.1 && std::isfinite(Total(opposite).Length()),"Reversed axis keeps finite material integration");
  }
  {
    auto p=Parameters(); EmbeddedSpear m; const double dt=.001, speed=.02;
    m.Step(p,root,axis,1,half,dt,still);
    double work=0.;
    for(int step=1;step<=10000;++step) {
      const bool up=step<=5000;
      const double z=up ? speed*step*dt : .1-speed*(step-5000)*dt;
      const Vec v(0,0,up ? speed : -speed);
      auto r=m.Step(p,root+Vec(0,0,z),axis,1,half,dt,[&](const Vec &){return v;});
      work+=Total(r).Dot(v)*dt;
      Require(Total(r).Length()<=p.bearingLimit*r.overlap+1e-6,"Crushing cycle respects the finite bearing cap");
    }
    Require(work>=0.,"Closed crushing/unloading cycle cannot generate net work");
    Require(Total(m.Step(p,root,axis,1,half,dt,still)).Length()<1e-6,"Unloading returns to a traction-free original passage");
    std::cout << "lateral_cycle_dissipated_work=" << work << '\n';
  }
  for(double angle:{.04,.08,.12}) {
    auto p=Parameters(); EmbeddedSpear m;
    const Vec tilted(std::cos(angle),0,std::sin(angle));
    const double dt=.001, speed=.12;
    m.Step(p,root,tilted,1,half,dt,still);
    double work=0.,peak=0.,overlap=0.;
    for(int step=1;step<=7000;++step) {
      auto r=m.Step(p,root-Vec(speed*step*dt,0,0),tilted,1,half,dt,reverse);
      const Vec f=Total(r), transverse=f-tilted*f.Dot(tilted);
      Require(std::isfinite(f.Length()) && transverse.Length()<=p.bearingLimit*r.overlap+1e-6,
              "Misaligned withdrawal remains finite and respects transverse capacity");
      Require(r.cuttingDrag==0.,"Misaligned withdrawal cannot apply a cutting force");
      work+=-f.X()*speed*dt;peak=std::max(peak,f.Length());overlap=r.overlap;
    }
    Require(overlap==0.,"Misaligned extraction reaches geometric exit without a release switch");
    Require(work>firstWork,"Misalignment retains real extraction resistance");
    std::cout << "misalignment=" << angle << " peak_force=" << peak << " extraction_work=" << work << '\n';
  }
  std::cout << "PASS: withdrawal contact history\n";
}
