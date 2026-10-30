// Capture actual gz-common unit-box geometry used by the pinned Ogre2 renderer.
#include <gz/common/MeshManager.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <iostream>
#include <iomanip>
int main()
{
 const auto* mesh=gz::common::MeshManager::Instance()->MeshByName("unit_box");
 if(!mesh)return 1;auto sub=mesh->SubMeshByIndex(0).lock();if(!sub)return 2;
 std::cout<<std::setprecision(17)<<"{\"gz_common_version\":\"7.4.0\",\"mesh\":\"unit_box\",\"vertices_flu\":[";
 for(unsigned i=0;i<sub->VertexCount();++i){if(i)std::cout<<',';auto p=sub->Vertex(i),n=sub->Normal(i);auto uv=sub->TexCoord(i);std::cout<<'['<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<n.X()<<','<<n.Y()<<','<<n.Z()<<','<<uv.X()<<','<<uv.Y()<<']';}
 std::cout<<"],\"indices\":[";for(unsigned i=0;i<sub->IndexCount();++i){if(i)std::cout<<',';std::cout<<sub->Index(i);}std::cout<<"]}\n";
}
