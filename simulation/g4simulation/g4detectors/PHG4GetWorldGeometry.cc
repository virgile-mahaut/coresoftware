#include "PHG4GetWorldGeometry.h"

#include <fstream>
#include <iostream>

#include <fun4all/Fun4AllReturnCodes.h>

#include <phool/PHCompositeNode.h>
#include <phool/PHIODataNode.h>  // for PHIODataNode
#include <phool/PHNode.h>
#include <phool/PHNodeIterator.h>  // for PHNodeIterator
#include <phool/PHObject.h>
#include <phool/getClass.h>
#include <phool/phool.h>  // for PHWHERE

#include <Geant4/G4Polyhedron.hh>
#include <Geant4/G4ThreeVector.hh>
#include <Geant4/G4Transform3D.hh>
#include <Geant4/G4TransportationManager.hh>
#include <Geant4/G4VPhysicalVolume.hh>
#include <Geant4/globals.hh>

PHG4GetWorldGeometry::PHG4GetWorldGeometry()
  : SubsysReco("GetWorldGeometry")
{
  std::cout << "Constructor PHG4GetWorldGeometry" << std::endl;
}

int PHG4GetWorldGeometry::InitRun(PHCompositeNode* topNode)
{
  std::cout << "InitRun PHG4GetWorldGeometry\n";
  PHNodeIterator iter(topNode);
  PHCompositeNode* runNode = dynamic_cast<PHCompositeNode*>(iter.findFirst("PHCompositeNode", "RUN"));
  if (!runNode)
  {
    std::cout << PHWHERE << "Run Node missing, doing nothing." << std::endl;
    throw std::runtime_error("Failed to find Run node in CaloGeomMappingv1::CreateGeomNode");
  }
  PHNodeIterator runIter(runNode);
  std::cout << "GetDetectorGeometry" << std::endl;
  GetDetectorGeometry(3);

  return Fun4AllReturnCodes::EVENT_OK;
}

PHG4GetWorldGeometry::~PHG4GetWorldGeometry()
{
  _physNames.clear();
}

void PHG4GetWorldGeometry::GetDetectorGeometry(const int& depth_max)
{
  const G4VPhysicalVolume* worldPV = G4TransportationManager::GetTransportationManager()->GetNavigatorForTracking()->GetWorldVolume();

  // Wander iteratively through the World and its subcomponents up to a given depth
  this->GetGeometry(worldPV, 0, depth_max, G4Transform3D());

  // Search for specific elements (optional)
  for (int i = 0; i < (int) _physNames.size(); i++)
  {
    std::cout << "Looking for " << _physNames[i] << " geometry.\n";
    this->GetPositionInWorld(_physNames[i]);
  }
}

void PHG4GetWorldGeometry::GetPositionInWorld(const G4String& physName)
{
  G4TransportationManager* transportationManager = G4TransportationManager::GetTransportationManager();
  int nWorlds = transportationManager->GetNoWorlds();

  std::vector<G4PhysicalVolumesSearchScene::Findings> findingsVector;
  std::vector<G4VPhysicalVolume*>::iterator iterWorld = transportationManager->GetWorldsIterator();
  for (int i = 0; i < nWorlds; i++, iterWorld++)
  {
    G4PhysicalVolumeModel searchModel(*iterWorld);
    G4ModelingParameters mp;  // Default -n no culling.
    searchModel.SetModelingParameters(&mp);
    G4PhysicalVolumesSearchScene searchScene(&searchModel, physName);
    searchModel.DescribeYourselfTo(searchScene);

    for (const auto& findings : searchScene.GetFindings())
    {
      findingsVector.push_back(findings);
    }
  }

  G4Transform3D transform;
  G4Transform3D transform_inverse;

  std::ofstream fout;
  fout.open(("geometry_components_" + physName + ".txt"), std::ios::app);

  for (const auto& findings : findingsVector)
  {
    fout << findings.fFoundBasePVPath
         << ' ' << findings.fpFoundPV->GetName()
         << ' ' << findings.fFoundPVCopyNo
         << G4endl;

    const G4ThreeVector pos = findings.fFoundObjectTransformation.getTranslation();
    const G4RotationMatrix mtx = findings.fFoundObjectTransformation.getRotation();
    const G4double cosb = std::sqrt(mtx.xx() * mtx.xx() + mtx.yx() * mtx.yx());
    G4double x, y, z;
    if (cosb > 1e-4)
    {
      x = std::atan2(mtx.zy(), mtx.zz());
      y = std::atan2(-mtx.zx(), cosb);
      z = std::atan2(mtx.yx(), mtx.xx());
    }
    else
    {
      x = std::atan2(-mtx.yz(), mtx.yy());
      y = std::atan2(-mtx.zx(), cosb);
      z = 0.0;
    }
    const G4ThreeVector rot(x, y, z);
    fout << "position: " << pos << G4endl;
    fout << "rotation: " << rot << G4endl;
    const auto polyhedron = findings.fpFoundPV->GetLogicalVolume()->GetSolid()->GetPolyhedron();

    transform = findings.fFoundObjectTransformation;
    polyhedron->Transform(transform);

    G4int noVertices = polyhedron->GetNoVertices();
    fout << "polyhedron has " << noVertices << " vertices" << G4endl;
    for (G4int i = 1; i <= noVertices; i++)
    {
      fout << "xyz(" << i << ") = " << polyhedron->GetVertex(i) << G4endl;
    }
    polyhedron->Transform(transform.inverse());  // Don't modify the polyhedron
  }
}

void PHG4GetWorldGeometry::GetGeometry(const G4VPhysicalVolume* const volumePtr,
                                       const G4int& depth, const G4int& depth_max,
                                       const G4Transform3D& mother_transform)
{
  const G4LogicalVolume* logicalPtr = volumePtr->GetLogicalVolume();
  const G4VSolid* solidPtr = logicalPtr->GetSolid();

  // Build local transform from the mother placement
  // Local rotation
  G4RotationMatrix local_rotation;  // Identity by default
  if (volumePtr->GetRotation() != nullptr)
  {
    local_rotation = *(volumePtr->GetRotation());
    local_rotation.invert();  // Warning, one must use the inverse rotation matrix
  }
  // Local translation
  const G4ThreeVector local_position = volumePtr->GetTranslation();
  const G4Transform3D local_transform(local_rotation, local_position);

  // Compose: global position = mother x local
  const G4Transform3D global_transform = mother_transform * local_transform;

  // Extract global position/rotation
  const G4ThreeVector position = global_transform.getTranslation();
  const G4RotationMatrix rotation_mat = global_transform.getRotation();

  std::size_t daughterCount = logicalPtr->GetNoDaughters();

  // Print the subcomponents' properties
  std::ofstream fout;
  fout.open("world_geometry_" + std::to_string(depth_max) + ".txt", std::ios::app);

  // Print the name
  fout << "name: " << volumePtr->GetName() << G4endl;

  // Print the position.
  fout << "position: " << position << G4endl;

  // Print the 3 rotation angles (convention: R = Rx Ry Rz)
  G4ThreeVector rotation;
  if (true)
  {
    const G4double cosb = std::sqrt(rotation_mat.xx() * rotation_mat.xx() + rotation_mat.yx() * rotation_mat.yx());
    G4double x, y, z;
    if (cosb > 1e-4)
    {
      x = std::atan2(rotation_mat.zy(), rotation_mat.zz());
      y = std::atan2(-rotation_mat.zx(), cosb);
      z = std::atan2(rotation_mat.yx(), rotation_mat.xx());
    }
    else
    {
      x = std::atan2(-rotation_mat.yz(), rotation_mat.yy());
      y = std::atan2(-rotation_mat.zx(), cosb);
      z = 0.0;
    }
    rotation.setX(x);
    rotation.setY(y);
    rotation.setZ(z);
  }
  fout << "rotation: " << rotation << G4endl;

  if (G4Polyhedron* polyhedron = solidPtr->GetPolyhedron())
  {
    // Print the 8 vertices of the solid in global coordinates.
    polyhedron->Transform(global_transform);
    const int noVertices = polyhedron->GetNoVertices();
    fout << "polyhedron: " << G4endl;
    fout << "noVertices: " << noVertices << G4endl;
    fout << "vertices: " << G4endl;
    for (G4int i = 1; i <= noVertices; i++)
    {
      fout << "xyz(" << i << ") = " << polyhedron->GetVertex(i) << G4endl;
    }
    polyhedron->Transform(global_transform.inverse());  // Don't modify the polyhedron
  }

  fout.close();

  // Do the same for all daughters up to a maximum depth
  if (depth < depth_max)
  {
    for (size_t i = 0; i < daughterCount; i++)
    {
      G4VPhysicalVolume* daughter = logicalPtr->GetDaughter(i);
      this->GetGeometry(daughter, depth + 1, depth_max, global_transform);
    }
  }
}
