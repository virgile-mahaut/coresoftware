#ifndef PHG4GetWorldGeometry_H__
#define PHG4GetWorldGeometry_H__

#include <fun4all/SubsysReco.h>

#include <Geant4/G4PhysicalVolumeModel.hh>
#include <Geant4/G4PhysicalVolumesSearchScene.hh>
#include <Geant4/G4RotationMatrix.hh>
#include <Geant4/G4ThreeVector.hh>
#include <Geant4/G4Transform3D.hh>
#include <Geant4/G4VPhysicalVolume.hh>
#include <Geant4/globals.hh>

class PHG4GetWorldGeometry : public SubsysReco
{
 public:
  //! constructor
  PHG4GetWorldGeometry();

  //! destructor
  ~PHG4GetWorldGeometry();

  int InitRun(PHCompositeNode* topNode) override;

  void GetDetectorGeometry(const int& depth_max);

  void GetGeometry(const G4VPhysicalVolume* const volumePtr,
                   const G4int& depth, const G4int& depth_max,
                   const G4Transform3D& mother_transform);

  void GetPositionInWorld(const G4String& physName);

  void SetDepthMax(const int& depth_max) { _depth_max = depth_max; }
  void SetPhysName(const std::string& physName) { _physNames.push_back(physName); }

 private:
  int _depth_max = 0;
  std::vector<std::string> _physNames;
};

#endif
