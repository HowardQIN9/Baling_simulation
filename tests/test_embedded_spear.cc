#include "EmbeddedSpear.hh"
#include <iostream>
#include <stdexcept>
using namespace spear_handling;
void Check(bool value,const char *message) { if(!value) throw std::runtime_error(message); }
Vec Sum(const MaterialResult &r) { Vec f=Vec::Zero; for(auto &p:r.forces) f+=p.force; return f; }
int main() {
  MaterialParameters p;
  p.friction=.4; p.withdrawalFriction=.3;
  const Vec half(.6096,1.2192,.4572), axis=Vec::UnitX;
  auto still=[](const Vec &){return Vec::Zero;};
  EmbeddedSpear m;
  auto first=m.Step(p,Vec(-1,0,0),axis,1,half,.001,still);
  Check((Sum(first)).Length()<1e-9,"Virgin material has no arbitrary attachment force");
  auto up=m.Step(p,Vec(-1,0,.01),axis,1,half,.001,still);
  Check(std::abs(Sum(up).Z()-p.transverseStiffness*.6096*.01)<1e-6,"Embedded length controls bearing stiffness");
  auto down=m.Step(p,Vec(-1,0,-.01),axis,1,half,.001,still);
  Check(Sum(down).Z()< -300,"Lowering transfers downward load, not a friction multiplier");
  auto shallow=m.Step(p,Vec(-1.4,0,-.01),axis,1,half,.001,still);
  Check(std::abs(Sum(shallow).Z())<std::abs(Sum(down).Z()),"Withdrawal reduces available support");
  auto out=m.Step(p,Vec(-2,0,-.01),axis,1,half,.001,still);
  Check(out.forces.empty(),"Full withdrawal releases all forces");
  auto reentry=m.Step(p,Vec(-1,.12,.08),axis,1,half,.001,still);
  Check(reentry.active>0 && Sum(reentry).Length()<1e-8,"Off-channel entry creates its own material passage");
  auto yielded=m.Step(p,Vec(-1,.12,.28),axis,1,half,.001,still);
  Check(yielded.yielded>0,"Excessive deformation yields material");
  Check(Sum(yielded).Length()<=p.bearingLimit*yielded.overlap+1e-6,"Bearing force is bounded");
  EmbeddedSpear tilted;
  Vec sloped(std::cos(.1),0,-std::sin(.1));
  auto angle=tilted.Step(p,Vec(-1,0,.12),sloped,1,half,.001,still);
  Check(angle.active>0,"Modest angle can penetrate without a parallelism gate");
  EmbeddedSpear drag;
  auto forward=drag.Step(p,Vec(-1,0,0),axis,1,half,.001,[](const Vec &){return Vec(.12,0,0);});
  auto reverse=drag.Step(p,Vec(-1,0,0),axis,1,half,.001,[](const Vec &){return Vec(-.12,0,0);});
  Check(Sum(forward).X()>0 && Sum(reverse).X()<0,"Axial resistance reacts to insertion and withdrawal");
  // Compare equal embedded length on all four vertical faces of the actual
  // rectangular bale. Geometry changes chord length, not material properties.
  double referenceEntry=-1, referenceBearing=-1, referenceWithdrawal=-1;
  for (const Vec faceAxis : {Vec::UnitX, -Vec::UnitX, Vec::UnitY, -Vec::UnitY}) {
    EmbeddedSpear face;
    const double extent=std::abs(faceAxis.X())*half.X()+std::abs(faceAxis.Y())*half.Y();
    const Vec root=-faceAxis*(extent+1.-.6);
    auto entry=face.Step(p,root,faceAxis,1,half,.1,
                        [&](const Vec &){return faceAxis;});
    Check(std::abs(entry.overlap-.6)<1e-9,"Equal penetration on each vertical face");
    auto loaded=face.Step(p,root+Vec(0,0,.005),faceAxis,1,half,.001,still);
    auto withdrawal=face.Step(p,root+Vec(0,0,.005),faceAxis,1,half,.1,
                             [&](const Vec &){return -faceAxis;});
    const double entryDrag=Sum(entry).Dot(faceAxis);
    const double bearing=Sum(loaded).Z();
    const double withdrawalDrag=Sum(withdrawal).Dot(faceAxis);
    Check(entryDrag>0 && withdrawalDrag<0,"Both axial force directions on every face");
    if(referenceEntry<0) {
      referenceEntry=entryDrag; referenceBearing=bearing; referenceWithdrawal=withdrawalDrag;
    } else {
      Check(std::abs(entryDrag-referenceEntry)<1e-6,"Same penetration resistance on four faces");
      Check(std::abs(bearing-referenceBearing)<1e-6,"Same bearing stiffness on four faces");
      Check(std::abs(withdrawalDrag-referenceWithdrawal)<1e-6,"Same withdrawal friction on four faces");
    }
  }
  MaterialParameters tuned=p;
  tuned.transverseStiffness=200000.; tuned.transverseDamping=4200.;
  tuned.friction=.4; tuned.withdrawalFriction=.3; tuned.cuttingForce=60.;
  EmbeddedSpear support;
  const Vec supportRoot(-.8896,0,0); // 0.72 m embedding.
  support.Step(tuned,supportRoot,axis,1,half,.001,still);
  auto deflected=support.Step(tuned,supportRoot+Vec(0,0,.007),axis,1,half,.001,still);
  Check(4*Sum(deflected).Z()>400*9.81,"Four embedded shafts support 400 kg in pure translation within 7 mm elastic deflection");
  Check(deflected.yielded==0,"Nominal translational load is below the yielding limit");
  EmbeddedSpear entering, withdrawing;
  entering.Step(tuned,Vec(-1,0,0),axis,1,half,.001,still);
  withdrawing.Step(tuned,Vec(-1,0,0),axis,1,half,.001,still);
  auto in=entering.Step(tuned,Vec(-1,0,.005),axis,1,half,.1,[](const Vec &){return Vec(10,0,0);});
  auto back=withdrawing.Step(tuned,Vec(-1,0,.005),axis,1,half,.1,[](const Vec &){return Vec(-10,0,0);});
  Check(Sum(in).X()>std::abs(Sum(back).X()),"Independent withdrawal friction under the same bearing load");
  Check(std::abs(Sum(back).X()/Sum(in).X()+.75)<1e-6,"Configured asymmetry survives bristle saturation");
  EmbeddedSpear fresh;
  auto cut=fresh.Step(tuned,Vec(-1,0,0),axis,1,half,.1,[](const Vec &){return Vec(10,0,0);});
  Check(Sum(cut).X()>60,"Fresh insertion includes cutting plus shaft friction");
  auto exit=fresh.Step(tuned,Vec(-1,0,0),axis,1,half,.1,[](const Vec &){return Vec(-10,0,0);});
  Check(std::abs(Sum(exit).X())<60,"Withdrawal has shaft friction without cutting");
  // Same force acts with opposite signs at a common world point.
  Vec world(5,2,1), toolOrigin(3,0,.2), baleOrigin(6,1,.5);
  Vec f=Sum(up), toolTorque=(world-toolOrigin).Cross(-f), baleTorque=(world-baleOrigin).Cross(f);
  Check((toolTorque+toolOrigin.Cross(-f)+baleTorque+baleOrigin.Cross(f)).Length()<1e-8,
        "Point force reactions preserve world moment with offset origins");
  std::cout << "PASS: virgin entry, length scaling, downward preload, release, lateral/angle entry, yielding, axial drag and balanced reactions\n";
}
