// Rounded-rim chamfer: 10 mm cube, four vertical r=1 fillets, 0.2 x 0.2 chamfer along the
// whole top rim. Fixture construction and QA are untimed; only MakeChamfer is timed.
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <OSD_ThreadPool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS.hxx>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

std::string serialized(const TopoDS_Shape& s){std::ostringstream o;BRepTools::Write(s,o);return o.str();}
bool vertical(const TopoDS_Edge& e){TopoDS_Vertex a,b;TopExp::Vertices(e,a,b);auto p=BRep_Tool::Pnt(a),q=BRep_Tool::Pnt(b);return std::abs(p.X()-q.X())<1e-9&&std::abs(p.Y()-q.Y())<1e-9;}
int main(int argc,char**argv){
  if(argc<3)return 2;
  const int samples=std::stoi(argv[1]);const double d=std::stod(argv[2]);
  OSD_ThreadPool::DefaultPool()->Init(1);
  const TopoDS_Shape box=BRepPrimAPI_MakeBox(10.,10.,10.).Shape();
  BRepFilletAPI_MakeFillet fillet(box);
  for(TopExp_Explorer it(box,TopAbs_EDGE);it.More();it.Next()){auto e=TopoDS::Edge(it.Current());if(vertical(e))fillet.Add(1.,e);}
  fillet.Build();if(!fillet.IsDone())throw std::runtime_error("fillet failed");
  const TopoDS_Shape source=fillet.Shape();const auto original=serialized(source);
  const double pi=std::acos(-1.);
  const double expected=1000.-40.+10.*pi-(32.+2.*pi)*d*d/2.+pi*d*d*d/3.;
  std::string reference;std::cout<<std::setprecision(17);
  for(int i=0;i<=samples;++i){
    BRepBuilderAPI_Copy copy(source,true,false);const auto input=copy.Shape();
    TopTools_IndexedDataMapOfShapeListOfShape faces;TopExp::MapShapesAndAncestors(input,TopAbs_EDGE,TopAbs_FACE,faces);
    TopoDS_Edge chosen;TopoDS_Face top;
    for(int k=1;k<=faces.Extent();++k){auto e=TopoDS::Edge(faces.FindKey(k));TopoDS_Vertex a,b;TopExp::Vertices(e,a,b);auto p=BRep_Tool::Pnt(a),q=BRep_Tool::Pnt(b);
      if(std::abs(p.Z()-10.)<1e-9&&std::abs(q.Z()-10.)<1e-9&&std::abs(p.Y())<1e-9&&std::abs(q.Y())<1e-9){chosen=e;
        for(const auto& f:faces.FindFromIndex(k)){TopoDS_Vertex fa,fb;bool up=true;for(TopExp_Explorer v(f,TopAbs_VERTEX);v.More();v.Next())up&=std::abs(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())).Z()-10.)<1e-9;if(up)top=TopoDS::Face(f);}}}
    if(chosen.IsNull()||top.IsNull())throw std::runtime_error("selection");
    auto start=std::chrono::steady_clock::now();
    auto chamfer=std::make_unique<BRepFilletAPI_MakeChamfer>(input);
    chamfer->Add(d,d,chosen,top);
    chamfer->Build();if(!chamfer->IsDone())throw std::runtime_error("chamfer failed");
    const auto output=chamfer->Shape();
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    const auto serial=serialized(output);
    if(i==0){reference=serial;if(argc>3)BRepTools::Write(output,argv[3]);}
    else if(serial!=reference)throw std::runtime_error("nonrepeatable output");
    if(original!=serialized(source))throw std::runtime_error("mutated input");
    if(i==samples){
      if(!BRepCheck_Analyzer(output,true,false,true).IsValid())throw std::runtime_error("invalid shape");
      GProp_GProps props;BRepGProp::VolumeProperties(output,props,1e-9);
      int n=0;for(TopExp_Explorer it(output,TopAbs_FACE);it.More();it.Next())++n;
      std::cerr<<"QA valid 1 faces "<<n<<" volume "<<props.Mass()<<" expected "<<expected<<" error "<<props.Mass()-expected<<'\n';
      if(std::abs(props.Mass()-expected)>1e-6)throw std::runtime_error("volume");
    }
    std::cout<<"{\"engine\":\"occt\",\"sample\":"<<i<<",\"warmup\":"<<(i==0?"true":"false")<<",\"ms\":"<<ms<<"}"<<std::endl;
  }
}
