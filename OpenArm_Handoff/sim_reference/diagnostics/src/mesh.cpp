// Model-only triangle surface distance checks for a known set of transforms.
#include <fcl/fcl.h>
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <iostream>
using namespace fcl;
using Mesh=BVHModel<OBBRSSd>;
int main(){
  int n,k;
  if(!(std::cin>>n>>k))return 1;
  std::vector<std::shared_ptr<Mesh>> geom;
  for(int i=0;i<n;i++){
    std::string path; double x,y,z; std::cin>>path>>x>>y>>z;
    Assimp::Importer importer;
    auto scene=importer.ReadFile(path,aiProcess_Triangulate|aiProcess_PreTransformVertices|aiProcess_JoinIdenticalVertices);
    if(!scene||!scene->mNumMeshes)return 2;
    auto b=std::make_shared<Mesh>(); b->beginModel();
    for(unsigned m=0;m<scene->mNumMeshes;m++){
      auto mesh=scene->mMeshes[m];
      std::vector<Vector3d> vs;
      std::vector<Triangle> ts;
      for(unsigned l=0;l<mesh->mNumVertices;l++){
        auto v=mesh->mVertices[l];vs.emplace_back(v.x*x,v.y*y,v.z*z);
      }
      for(unsigned l=0;l<mesh->mNumFaces;l++){
        auto f=mesh->mFaces[l]; if(f.mNumIndices!=3)return 3;
        ts.emplace_back(f.mIndices[0],f.mIndices[x*y*z<0?2:1],f.mIndices[x*y*z<0?1:2]);
      }
      b->addSubModel(vs,ts);
    }
    if(b->endModel()!=0)return 4;
    geom.push_back(b);
  }
  std::vector<std::pair<int,int>> pairs(k);
  for(auto &p:pairs)std::cin>>p.first>>p.second;
  std::vector<Transform3d> tf(n,Transform3d::Identity());
  int step;
  while(std::cin>>step){
    for(auto &t:tf)for(int r=0;r<3;r++)for(int c=0;c<4;c++)std::cin>>t(r,c);
    if(!std::cin)return 5;
    for(auto [a,b]:pairs){
      DistanceRequestd req;DistanceResultd res;
      double d=distance(geom.at(a).get(),tf.at(a),geom.at(b).get(),tf.at(b),req,res);
      std::cout<<step<<' '<<a<<' '<<b<<' '<<d<<'\n';
    }
  }
}
