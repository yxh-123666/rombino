// occt_bridge.cpp - STEP / IGES import bridge on top of Open CASCADE Technology 8.0.x.
// See occt_bridge.h for the contract. Everything OCCT-specific stays in this file.
//
// Licence of this file: LGPL-2.1 with the Open CASCADE exception 1.0 (same as OCCT), so that the
// DLL it is linked into can be rebuilt by anybody against a modified OCCT.

#include "occt_bridge.h"

#include <windows.h> // WIN32_LEAN_AND_MEAN and NOMINMAX come from the build system

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <istream>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <streambuf>
#include <string>
#include <string_view>
#include <vector>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomLib.hxx>
#include <Geom_Surface.hxx>
#include <HeaderSection_FileSchema.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESData_GlobalSection.hxx>
#include <IGESData_IGESModel.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepTools.hxx>
#include <ShapeUpgrade_ShapeDivideClosed.hxx>
#include <Interface_CheckIterator.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <Message_PrinterOStream.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressScope.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <OSD.hxx>
#include <OSD_Parallel.hxx>
#include <OSD_ThreadPool.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Resource_FormatType.hxx>
#include <gp_Torus.hxx>
#include <gp_Sphere.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Cone.hxx>
#include <gp_Ax1.hxx>

#include "fill.h" // after windows.h: the headers of OCCT include it with parts left out
#include <Quantity_ColorRGBA.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <ShapeProcess.hxx>
#include <Standard_Failure.hxx>
#include <Standard_OutOfMemory.hxx>
#include <Standard_Version.hxx>
#include <StepAP214_AppliedExternalIdentificationAssignment.hxx>
#include <StepBasic_Document.hxx>
#include <StepBasic_DocumentFile.hxx>
#include <StepBasic_ExternalSource.hxx>
#include <StepBasic_SourceItem.hxx>
#include <StepBasic_ConversionBasedUnitAndLengthUnit.hxx>
#include <StepBasic_SiUnitAndLengthUnit.hxx>
#include <StepData_StepModel.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_DocumentExplorer.hxx>
#include <XCAFPrs_Style.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>

// ------------------------------------------------------------------------------------------------
// Result storage (plain C++ containers, owned by the model)
// ------------------------------------------------------------------------------------------------
namespace {

using FaceStyles = NCollection_DataMap<TopoDS_Shape, XCAFPrs_Style, TopTools_ShapeMapHasher>;

struct MeshData {
  std::vector<float> pos, nrm, edgePts;
  std::vector<uint32_t> idx, edgeOff;
  std::vector<ocb_face_range> faces;
  std::string name;
  float bmin[3] = {0, 0, 0}, bmax[3] = {0, 0, 0};
  uint32_t solids = 0, facesNoMesh = 0, facesRepaired = 0, facesIncomplete = 0, facesDegenerate = 0, edges = 0;
  double noMeshArea = 0.0, incompleteArea = 0.0;
  double retryDeflection = 0.0, retryAngle = 0.35; // parameters for the per-face retry; 0 = no retry
  bool retryRelative = false;
  IMeshTools_MeshAlgoType mainAlgo = IMeshTools_MeshAlgoType_Watson;
  bool hasExact = false;
  double exArea = 0, exVol = 0, exMin[3] = {0, 0, 0}, exMax[3] = {0, 0, 0};
  TopoDS_Shape shape; // released after extraction
  XCAFPrs_Style defStyle;
  TDF_Label label;
  FaceStyles faceStyles; // colours of single faces
  bool joined = false;   // the shape is no longer the one that the label holds
};

struct NodeData {
  int32_t parent = -1, mesh = -1;
  bool hasColor = false, visible = true;
  float rgba[4] = {0.75f, 0.75f, 0.75f, 1.0f};
  double local[16], world[16];
  std::string name, product;
  uint32_t depth = 0;
};

double now() {
  static LARGE_INTEGER freq = [] {
    LARGE_INTEGER f;
    QueryPerformanceFrequency(&f);
    return f;
  }();
  LARGE_INTEGER t;
  QueryPerformanceCounter(&t);
  return double(t.QuadPart) / double(freq.QuadPart);
}

} // namespace

struct ocb_model {
  std::string error;
  std::vector<MeshData> meshes;
  std::vector<NodeData> nodes;
  ocb_info info{};
  std::string schema, unitName;
  bool ok = false;
};

namespace {

// ------------------------------------------------------------------------------------------------
// Messages: OCCT prints to std::cout by default. Replace that with a collector that keeps the
// last failure lines of the importing thread.
// ------------------------------------------------------------------------------------------------
thread_local std::string* t_log = nullptr;

class LogPrinter : public Message_Printer {
public:
  LogPrinter() { SetTraceLevel(Message_Fail); }

protected:
  void send(const TCollection_AsciiString& theString, const Message_Gravity theGravity) const override {
    if (theGravity < Message_Fail || t_log == nullptr || t_log->size() > 2000)
      return;
    if (!t_log->empty())
      t_log->append(" | ");
    t_log->append(theString.ToCString(), size_t(theString.Length()));
  }
};

// OCCT loads its message texts with Message_MsgFile::LoadFromEnv("CSF_XSMessage", "XSTEP") and
// ("CSF_SHMessage", "SHAPE"). With the variables unset this opens "XSTEP.us" and "SHAPE.us" in the
// CURRENT DIRECTORY (measured with ocb_cli --trace-files) and uses the built-in texts only when the
// files are missing. The current directory of a viewer is usually the folder of the opened model,
// so a file planted there would be parsed. Both variables are therefore pointed at the folder of
// this DLL (the read-only package folder of an installed app) before OCCT is used the first time.
// This changes three environment variables of the calling process.
void pinMessageFiles() {
  HMODULE self = nullptr;
  wchar_t path[1024];
  if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, reinterpret_cast<LPCWSTR>(&pinMessageFiles), &self))
    return;
  const DWORD n = GetModuleFileNameW(self, path, 1024);
  if (n == 0 || n >= 1024)
    return;
  wchar_t* slash = wcsrchr(path, L'\\');
  if (slash == nullptr)
    return;
  *slash = 0;
  SetEnvironmentVariableW(L"CSF_XSMessage", path);
  SetEnvironmentVariableW(L"CSF_SHMessage", path);
  SetEnvironmentVariableW(L"CSF_LANGUAGE", L"us");
}

void installMessenger() {
  static std::once_flag once;
  std::call_once(once, [] {
    pinMessageFiles();
    const occ::handle<Message_Messenger>& m = Message::DefaultMessenger();
    m->ChangePrinters().Clear();
    m->AddPrinter(new LogPrinter());
  });
}

// ------------------------------------------------------------------------------------------------
// Progress + cancel
// ------------------------------------------------------------------------------------------------
class Progress : public Message_ProgressIndicator {
public:
  Progress(ocb_progress_fn fn, void* user) : myFn(fn), myUser(user) {}

  void SetPhase(int phase) {
    myPhase.store(phase);
    myLast.store(0.0);
    Report(phase, 0.0, true);
  }
  bool Cancelled() const { return myCancel.load(std::memory_order_relaxed); }

  // Can be called from any thread. Calls into the host at most every 30 ms.
  void Report(int phase, double fraction, bool force) {
    if (myFn == nullptr || Cancelled())
      return;
    const double t = now();
    double last = myLast.load(std::memory_order_relaxed);
    if (!force && t - last < 0.030)
      return;
    if (!myLast.compare_exchange_strong(last, t) && !force)
      return;
    std::lock_guard<std::mutex> lock(myCallMutex);
    if (myFn(myUser, phase, fraction < 0 ? 0 : (fraction > 1 ? 1 : fraction)) != 0)
      myCancel.store(true);
  }

protected:
  bool UserBreak() override { return Cancelled(); }
  void Show(const Message_ProgressScope&, const bool isForce) override { Report(myPhase.load(), GetPosition(), isForce); }

private:
  ocb_progress_fn myFn;
  void* myUser;
  std::atomic<int> myPhase{0};
  std::atomic<double> myLast{0.0};
  std::atomic<bool> myCancel{false};
  std::mutex myCallMutex;
};

// ------------------------------------------------------------------------------------------------
// Input: a read-only stream over a memory block that reports progress and can be cancelled.
// Files are memory-mapped and fed through the same stream, so both entry points share one path.
// ------------------------------------------------------------------------------------------------
class MemBuf : public std::streambuf {
public:
  MemBuf(const char* data, size_t size, Progress* progress) : myData(data), mySize(size), myProgress(progress) {
    setg(const_cast<char*>(data), const_cast<char*>(data), const_cast<char*>(data));
  }

protected:
  int_type underflow() override {
    if (gptr() < egptr())
      return traits_type::to_int_type(*gptr());
    const size_t done = size_t(egptr() - myData);
    if (done >= mySize || (myProgress != nullptr && myProgress->Cancelled()))
      return traits_type::eof();
    const size_t chunk = std::min<size_t>(mySize - done, size_t(1) << 20);
    char* p = const_cast<char*>(myData) + done;
    setg(p, p, p + chunk);
    if (myProgress != nullptr)
      myProgress->Report(OCB_PHASE_READ, 0.6 * double(done) / double(mySize), false);
    return traits_type::to_int_type(*gptr());
  }
  pos_type seekoff(off_type off, std::ios_base::seekdir dir, std::ios_base::openmode) override {
    const off_type cur = off_type(gptr() - myData);
    off_type target = dir == std::ios_base::beg ? off : dir == std::ios_base::cur ? cur + off : off_type(mySize) + off;
    if (target < 0 || target > off_type(mySize))
      return pos_type(off_type(-1));
    char* b = const_cast<char*>(myData);
    setg(b, b + target, b + target);
    return pos_type(target);
  }
  pos_type seekpos(pos_type pos, std::ios_base::openmode mode) override { return seekoff(off_type(pos), std::ios_base::beg, mode); }

private:
  const char* myData;
  size_t mySize;
  Progress* myProgress;
};

struct MappedFile {
  HANDLE file = INVALID_HANDLE_VALUE, mapping = nullptr;
  const char* data = nullptr;
  size_t size = 0;
  bool open(const wchar_t* path) {
    file = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_FLAG_SEQUENTIAL_SCAN, nullptr);
    if (file == INVALID_HANDLE_VALUE)
      return false;
    LARGE_INTEGER sz;
    if (!GetFileSizeEx(file, &sz))
      return false;
    size = size_t(sz.QuadPart);
    if (size == 0)
      return true;
    mapping = CreateFileMappingW(file, nullptr, PAGE_READONLY, 0, 0, nullptr);
    if (mapping == nullptr)
      return false;
    data = static_cast<const char*>(MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, 0));
    return data != nullptr;
  }
  ~MappedFile() {
    if (data != nullptr)
      UnmapViewOfFile(data);
    if (mapping != nullptr)
      CloseHandle(mapping);
    if (file != INVALID_HANDLE_VALUE)
      CloseHandle(file);
  }
};

// ------------------------------------------------------------------------------------------------
// Small helpers
// ------------------------------------------------------------------------------------------------
std::string toUtf8(const TCollection_ExtendedString& s) {
  std::string out(size_t(s.LengthOfCString()), '\0');
  if (!out.empty()) {
    Standard_PCharacter p = out.data();
    s.ToUTF8CString(p);
  }
  return out;
}

std::string wideToUtf8(const wchar_t* w) {
  const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
  std::string s(n > 0 ? size_t(n - 1) : 0, '\0');
  if (n > 1)
    WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
  return s;
}

// Names ought to be plain ASCII or UTF-8, but many programs write them in the code page of the
// computer they run on and do not say which. Finds the most likely one for a whole file.
unsigned codePageOf(const char* data, size_t size, bool iges) {
  const char* const end = data + size;
  std::vector<std::string_view> pieces; // from the first byte that is not ASCII to the end of the text
  for (const char* p = data; p < end && pieces.size() < 2000;) {
    if ((*p & 0x80) == 0) {
      ++p;
      continue;
    }
    const char* q = p;
    while (q < end && *q != '\'' && *q != ',' && *q != ';' && *q != '\r' && *q != '\n' && q - p < 500)
      ++q;
    // A long text in an IGES file goes on in the next line, after column 72, even within a letter.
    size_t column = 0;
    while (column < 80 && p - column > data && p[-1 - ptrdiff_t(column)] != '\n')
      ++column;
    if (!iges || (column > 0 && column + size_t(q - p) < 72))
      pieces.emplace_back(p, size_t(q - p));
    p = q;
  }
  const auto fits = [&](unsigned page) {
    return std::all_of(pieces.begin(), pieces.end(), [&](std::string_view t) { return MultiByteToWideChar(page, MB_ERR_INVALID_CHARS, t.data(), int(t.size()), nullptr, 0) > 0; });
  };
  if (pieces.empty() || fits(CP_UTF8))
    return CP_UTF8;
  // Chinese: the bytes come in pairs. European letters mostly stand alone.
  bool pairs = true, alone = true, kana = false;
  for (const std::string_view t : pieces)
    for (size_t i = 0, run = 0; i <= t.size(); ++i) {
      const unsigned char c = i < t.size() ? static_cast<unsigned char>(t[i]) : 0, after = i + 1 < t.size() ? static_cast<unsigned char>(t[i + 1]) : 0;
      kana = kana || (c == 0x83 && after >= 0x40 && after <= 0x96) || (c == 0x82 && after >= 0x9F && after <= 0xF1);
      if (c >= 0x80) {
        pairs = pairs && c >= 0xA1 && c != 0xFF;
        alone = ++run == 1 && alone;
      } else {
        pairs = pairs && run % 2 == 0;
        run = 0;
      }
    }
  const unsigned own = GetACP();
  const bool asian = (own == 932 || own == 936 || own == 949 || own == 950) && fits(own);
  if (pairs && (asian || fits(936)))
    return asian ? own : 936;
  if (kana && fits(932))
    return 932;
  if (asian && !alone)
    return own;
  return own >= 1250 && own <= 1258 ? own : 1252;
}

// The library was told to take every byte for a letter; here they become the text that was meant.
std::string labelName(const TDF_Label& label, unsigned codePage) {
  occ::handle<TDataStd_Name> name;
  if (label.IsNull() || !label.FindAttribute(TDataStd_Name::GetID(), name))
    return std::string();
  const TCollection_ExtendedString& text = name->Get();
  std::string bytes;
  bool raw = false;
  for (int i = 1; i <= text.Length(); ++i) {
    const char16_t c = text.Value(i);
    if (c > 0xFF)
      return toUtf8(text); // written as \X2\...: already right
    raw = raw || c >= 0x80;
    bytes.push_back(static_cast<char>(c));
  }
  if (!raw)
    return bytes;
  const int n = MultiByteToWideChar(codePage, MB_ERR_INVALID_CHARS, bytes.data(), int(bytes.size()), nullptr, 0);
  if (n <= 0)
    return toUtf8(text);
  std::wstring wide(size_t(n), L'\0');
  MultiByteToWideChar(codePage, MB_ERR_INVALID_CHARS, bytes.data(), int(bytes.size()), wide.data(), n);
  return wideToUtf8(wide.c_str());
}

void toMatrix(const gp_Trsf& t, double m[16]) { // column-major, p' = M * p
  for (int c = 0; c < 4; ++c)
    for (int r = 0; r < 3; ++r)
      m[c * 4 + r] = t.Value(r + 1, c + 1);
  m[3] = m[7] = m[11] = 0.0;
  m[15] = 1.0;
}

bool styleColor(const XCAFPrs_Style& style, float rgba[4]) {
  Quantity_ColorRGBA c;
  if (!style.Material().IsNull())
    c = style.Material()->BaseColor();
  else if (style.IsSetColorSurf())
    c = style.GetColorSurfRGBA();
  else if (style.IsSetColorCurv())
    c = Quantity_ColorRGBA(style.GetColorCurv());
  else
    return false;
  rgba[0] = float(c.GetRGB().Red());
  rgba[1] = float(c.GetRGB().Green());
  rgba[2] = float(c.GetRGB().Blue());
  rgba[3] = c.Alpha();
  return true;
}

enum class Sniff { Unknown, Step, Iges };

Sniff sniff(const char* data, size_t size) {
  size_t i = 0;
  if (size >= 3 && (unsigned char)data[0] == 0xEF && (unsigned char)data[1] == 0xBB && (unsigned char)data[2] == 0xBF)
    i = 3;
  while (i < size && (data[i] == ' ' || data[i] == '\t' || data[i] == '\r' || data[i] == '\n'))
    ++i;
  if (size - i >= 13 && std::memcmp(data + i, "ISO-10303-21;", 13) == 0)
    return Sniff::Step;
  // IGES: fixed 80-column records, column 73 holds the section letter, first record is 'S' (or 'B'/'C' for binary/compressed flags)
  if (size >= 80 && (data[72] == 'S' || data[72] == 'B' || data[72] == 'C')) {
    bool digits = true;
    for (int k = 73; k < 80; ++k)
      digits = digits && (data[k] == ' ' || (data[k] >= '0' && data[k] <= '9'));
    if (digits)
      return Sniff::Iges;
  }
  // tolerate leading comments / unusual headers: look for the STEP magic in the first 1 KB
  const size_t n = std::min<size_t>(size, 1024);
  for (size_t k = 0; k + 13 <= n; ++k)
    if (std::memcmp(data + k, "ISO-10303-21;", 13) == 0)
      return Sniff::Step;
  return Sniff::Unknown;
}

// A STEP file can name other files ("external references", AP203/AP214 multi-file assemblies).
// STEPCAFControl_Reader::Transfer opens those paths (absolute, relative or UNC) without asking.
// For a viewer that opens untrusted files this is a file-probe / SMB-credential-leak vector, so the
// names are blanked in the loaded model before the transfer; OCCT then skips them.
// Length unit of a STEP file, by majority vote over its length-unit entities. Used when OCCT's own
// STEPControl_Reader::FileUnits() finds none (seen on a Creo AP242 file; the geometry was still
// converted correctly, only the reported name was empty).
std::string lengthUnitFromModel(const occ::handle<StepData_StepModel>& model) {
  std::map<std::string, int> votes;
  const int nb = model->NbEntities();
  for (int i = 1; i <= nb; ++i) {
    const occ::handle<Standard_Transient> ent = model->Value(i);
    if (ent.IsNull())
      continue;
    if (occ::handle<StepBasic_SiUnitAndLengthUnit> si = occ::down_cast<StepBasic_SiUnitAndLengthUnit>(ent)) {
      std::string name;
      if (si->HasPrefix()) {
        switch (si->Prefix()) {
          case StepBasic_spKilo: name = "kilo"; break;
          case StepBasic_spDeci: name = "deci"; break;
          case StepBasic_spCenti: name = "centi"; break;
          case StepBasic_spMilli: name = "milli"; break;
          case StepBasic_spMicro: name = "micro"; break;
          case StepBasic_spNano: name = "nano"; break;
          default: name = "?"; break;
        }
      }
      ++votes[name + "metre"];
    } else if (occ::handle<StepBasic_ConversionBasedUnitAndLengthUnit> cb = occ::down_cast<StepBasic_ConversionBasedUnitAndLengthUnit>(ent)) {
      if (!cb->Name().IsNull())
        ++votes[cb->Name()->ToCString()];
    }
  }
  std::string best;
  int bestVotes = 0;
  for (const auto& v : votes)
    if (v.second > bestVotes) {
      best = v.first;
      bestVotes = v.second;
    }
  return best;
}

uint32_t neutralizeExternalReferences(const occ::handle<StepData_StepModel>& model, uint32_t& externalFiles) {
  uint32_t n = 0;
  externalFiles = 0;
  const occ::handle<TCollection_HAsciiString> empty = new TCollection_HAsciiString("");
  const int nb = model->NbEntities();
  for (int i = 1; i <= nb; ++i) {
    const occ::handle<Standard_Transient> ent = model->Value(i);
    if (ent.IsNull())
      continue;
    if (occ::handle<StepBasic_Document> doc = occ::down_cast<StepBasic_Document>(ent)) {
      if (ent->IsKind(STANDARD_TYPE(StepBasic_DocumentFile)))
        ++externalFiles;
      doc->SetName(empty);
      doc->SetId(empty);
      ++n;
    } else if (occ::handle<StepAP214_AppliedExternalIdentificationAssignment> aeia =
                 occ::down_cast<StepAP214_AppliedExternalIdentificationAssignment>(ent)) {
      aeia->SetAssignedId(empty);
      ++n;
    } else if (occ::handle<StepBasic_ExternalSource> src = occ::down_cast<StepBasic_ExternalSource>(ent)) {
      src->SetSourceId(StepBasic_SourceItem());
      ++n;
    }
  }
  return n;
}

void collectFaceStyles(MeshData& md) {
  const TopoDS_Shape& shape = md.shape;

  // per-face styles defined on sub-shapes of this prototype
  NCollection_IndexedDataMap<TopoDS_Shape, XCAFPrs_Style, TopTools_ShapeMapHasher> styles;
  FaceStyles& faceStyles = md.faceStyles;
  if (!md.label.IsNull()) {
    XCAFPrs::CollectStyleSettings(md.label, TopLoc_Location(), styles);
    // most specific first: faces, then shells, solids, ... (same rule as RWMesh_ShapeIterator)
    for (int type = TopAbs_FACE; type >= TopAbs_COMPOUND; --type) {
      for (int i = 1; i <= styles.Extent(); ++i) {
        const TopoDS_Shape& key = styles.FindKey(i);
        if (key.ShapeType() != type)
          continue;
        const XCAFPrs_Style& st = styles.FindFromIndex(i);
        if (type == TopAbs_FACE) {
          faceStyles.Bind(key, st);
        } else {
          if (key.IsSame(shape) && key.ShapeType() != TopAbs_FACE)
            continue; // the prototype's own colour is carried by the node
          for (TopExp_Explorer ex(key, TopAbs_FACE); ex.More(); ex.Next())
            if (!faceStyles.IsBound(ex.Current()))
              faceStyles.Bind(ex.Current(), st);
        }
      }
    }
  }
}

// IGES files often hold nothing but surfaces that lie side by side. Joins those that touch, and
// makes a solid of what is closed, so that it has an inside and one common outside.
void joinFaces(MeshData& md, const Message_ProgressRange& range) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
  TopExp::MapShapes(md.shape, TopAbs_FACE, faces);
  if (faces.Extent() < 2 || faces.Extent() > 20000 || TopExp_Explorer(md.shape, TopAbs_SOLID).More())
    return;
  Bnd_Box box;
  BRepBndLib::Add(md.shape, box, false);
  if (box.IsVoid())
    return;
  collectFaceStyles(md);
  try {
    BRepBuilderAPI_Sewing sewing(std::sqrt(box.SquareExtent()) * 5e-5);
    for (int i = 1; i <= faces.Extent(); ++i)
      sewing.Add(faces(i));
    sewing.Perform(range);
    const TopoDS_Shape sewn = sewing.SewedShape();
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> now;
    if (!sewn.IsNull())
      TopExp::MapShapes(sewn, TopAbs_FACE, now);
    if (now.Extent() < faces.Extent()) // surfaces got lost: better loose than missing
      return;
    FaceStyles styles;
    for (int i = 1; i <= faces.Extent(); ++i)
      if (const XCAFPrs_Style* style = md.faceStyles.Seek(faces(i)))
        styles.Bind(sewing.IsModifiedSubShape(faces(i)) ? sewing.ModifiedSubShape(faces(i)) : faces(i), *style);
    BRep_Builder builder;
    TopoDS_Compound all;
    builder.MakeCompound(all);
    for (TopExp_Explorer ex(sewn, TopAbs_SHELL); ex.More(); ex.Next()) {
      const TopoDS_Shell& shell = TopoDS::Shell(ex.Current());
      TopoDS_Solid solid;
      if (BRep_Tool::IsClosed(shell)) {
        builder.MakeSolid(solid);
        builder.Add(solid, shell);
        if (BRepLib::OrientClosedSolid(solid)) {
          builder.Add(all, solid);
          continue;
        }
      }
      builder.Add(all, shell);
    }
    for (TopExp_Explorer ex(sewn, TopAbs_FACE, TopAbs_SHELL); ex.More(); ex.Next())
      builder.Add(all, ex.Current());
    md.faceStyles = styles;
    md.shape = all;
    md.joined = true;
  } catch (const Standard_Failure&) {
    // stays as it was
  }
}

// An edge that nobody sees on the real part: where a round face meets itself, or where it was
// divided into pieces of the same cylinder, cone, ball or ring.
bool onlyDivides(const TopoDS_Edge& edge, const NCollection_List<TopoDS_Shape>& faces) {
  if (faces.Extent() == 1)
    return BRep_Tool::IsClosed(edge, TopoDS::Face(faces.First()));
  if (faces.Extent() != 2)
    return false;
  const BRepAdaptor_Surface a(TopoDS::Face(faces.First()), false), b(TopoDS::Face(faces.Last()), false);
  if (a.GetType() != b.GetType())
    return false;
  const double distance = 1e-3, angle = 1e-4; // millimetres, radians
  const auto same = [&](double x, double y) { return std::abs(x - y) < distance; };
  switch (a.GetType()) {
  case GeomAbs_Cylinder:
    return same(a.Cylinder().Radius(), b.Cylinder().Radius()) && a.Cylinder().Axis().IsCoaxial(b.Cylinder().Axis(), angle, distance);
  case GeomAbs_Cone:
    return std::abs(std::abs(a.Cone().SemiAngle()) - std::abs(b.Cone().SemiAngle())) < angle && a.Cone().Apex().Distance(b.Cone().Apex()) < distance &&
           a.Cone().Axis().IsParallel(b.Cone().Axis(), angle);
  case GeomAbs_Sphere:
    return same(a.Sphere().Radius(), b.Sphere().Radius()) && a.Sphere().Location().Distance(b.Sphere().Location()) < distance;
  case GeomAbs_Torus:
    return same(a.Torus().MajorRadius(), b.Torus().MajorRadius()) && same(a.Torus().MinorRadius(), b.Torus().MinorRadius()) &&
           a.Torus().Location().Distance(b.Torus().Location()) < distance && a.Torus().Axis().IsParallel(b.Torus().Axis(), angle);
  default:
    return false;
  }
}

// ------------------------------------------------------------------------------------------------
// Mesh extraction for one prototype shape. Reads OCCT data only (no writes), so prototypes can be
// extracted in parallel.
// ------------------------------------------------------------------------------------------------
void extractMesh(MeshData& md, bool wantEdges, bool exactProps) {
  const TopoDS_Shape& shape = md.shape;

  if (!md.joined)
    collectFaceStyles(md);
  const FaceStyles& faceStyles = md.faceStyles;

  bool first = true;
  auto grow = [&](const gp_Pnt& p) {
    const float v[3] = {float(p.X()), float(p.Y()), float(p.Z())};
    for (int k = 0; k < 3; ++k) {
      if (first || v[k] < md.bmin[k])
        md.bmin[k] = v[k];
      if (first || v[k] > md.bmax[k])
        md.bmax[k] = v[k];
    }
    first = false;
  };

  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next())
    ++md.solids;

  // unique faces of the prototype (a face used twice inside one prototype is listed once per use
  // because the location differs; IsSame-duplicates with identical location are skipped)
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faceMap;
  TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
  md.faces.reserve(size_t(faceMap.Extent()));

  // Appends the triangulation of one face (or of a piece of a face) to the mesh arrays.
  // placed: the points are already where the face is, only the orientation rules still count.
  auto appendTriangulation = [&](const TopoDS_Face& face, const occ::handle<Poly_Triangulation>& tri, const TopLoc_Location& loc, bool placed = false) {
    const gp_Trsf trsf = loc.Transformation();
    const bool identity = loc.IsIdentity();
    // Orientation rules (same as OCCT's RWMesh_FaceIterator): a REVERSED face has its outward normal
    // opposite to the surface normal; a mirroring location flips the winding of the stored triangles.
    const bool mirrored = trsf.VectorialPart().Determinant() < 0.0;
    const bool faceReversed = face.Orientation() == TopAbs_REVERSED;
    const bool flipWinding = faceReversed != mirrored;
    const int nbNodes = tri->NbNodes();
    const int nbTris = tri->NbTriangles();
    const size_t v0 = md.pos.size() / 3;
    md.pos.resize((v0 + size_t(nbNodes)) * 3);
    md.nrm.resize((v0 + size_t(nbNodes)) * 3, 0.0f);

    // normals: stored ones, else from the surface at the node's UV, else area-weighted facet normals
    occ::handle<Geom_Surface> surf;
    if (!tri->HasNormals() && tri->HasUVNodes()) {
      // surface expressed in the frame of the triangulation nodes (face location removed)
      surf = BRep_Tool::Surface(TopoDS::Face(face.Located(TopLoc_Location())));
    }
    std::vector<unsigned char> needFacet;
    for (int n = 1; n <= nbNodes; ++n) {
      gp_Pnt p = tri->Node(n);
      gp_Dir d(0, 0, 1);
      bool have = false;
      if (tri->HasNormals()) {
        NCollection_Vec3<float> nv;
        tri->Normal(n, nv);
        if (nv.Modulus() > 0.0f) {
          d.SetCoord(nv.x(), nv.y(), nv.z());
          have = true;
        }
      } else if (!surf.IsNull()) {
        have = GeomLib::NormEstim(surf, tri->UVNode(n), Precision::Confusion(), d) <= 1;
      }
      if (!have) {
        if (needFacet.empty())
          needFacet.assign(size_t(nbNodes), 0);
        needFacet[size_t(n - 1)] = 1;
      }
      if (!identity) {
        if (!placed)
          p.Transform(trsf);
        if (have)
          d.Transform(trsf);
      }
      if (have && faceReversed)
        d.Reverse();
      float* pp = &md.pos[(v0 + size_t(n - 1)) * 3];
      pp[0] = float(p.X());
      pp[1] = float(p.Y());
      pp[2] = float(p.Z());
      if (have) {
        float* nn = &md.nrm[(v0 + size_t(n - 1)) * 3];
        nn[0] = float(d.X());
        nn[1] = float(d.Y());
        nn[2] = float(d.Z());
      }
      grow(p);
    }
    const size_t i0 = md.idx.size();
    md.idx.resize(i0 + size_t(nbTris) * 3);
    for (int t = 1; t <= nbTris; ++t) {
      int a, b, c;
      tri->Triangle(t).Get(a, b, c);
      if (flipWinding)
        std::swap(b, c);
      uint32_t* ii = &md.idx[i0 + size_t(t - 1) * 3];
      ii[0] = uint32_t(v0) + uint32_t(a - 1);
      ii[1] = uint32_t(v0) + uint32_t(b - 1);
      ii[2] = uint32_t(v0) + uint32_t(c - 1);
    }
    if (!needFacet.empty()) {
      for (int t = 0; t < nbTris; ++t) {
        const uint32_t* ii = &md.idx[i0 + size_t(t) * 3];
        const float* a = &md.pos[size_t(ii[0]) * 3];
        const float* b = &md.pos[size_t(ii[1]) * 3];
        const float* c = &md.pos[size_t(ii[2]) * 3];
        const float u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        const float fn[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        for (int k = 0; k < 3; ++k) {
          if (needFacet[size_t(ii[k]) - v0] != 0) {
            float* nn = &md.nrm[size_t(ii[k]) * 3];
            nn[0] += fn[0];
            nn[1] += fn[1];
            nn[2] += fn[2];
          }
        }
      }
      for (int n = 0; n < nbNodes; ++n) {
        if (needFacet[size_t(n)] == 0)
          continue;
        float* nn = &md.nrm[(v0 + size_t(n)) * 3];
        const float len = std::sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
        if (len > 0.0f) {
          nn[0] /= len;
          nn[1] /= len;
          nn[2] /= len;
        } else {
          nn[2] = 1.0f;
        }
      }
    }
  };

  // A triangulation that uses all its N nodes has at least N - 2 triangles. Fewer means BRepMesh
  // stopped part-way. That alone also happens harmlessly on tiny faces at coarse settings, so the
  // triangle area is then compared with the exact area of the face (only for these candidates,
  // which are rare, so the cost is small): more than 10 % off counts as incomplete.
  // Returns the exact area of the face when it is incomplete, otherwise 0.
  auto incompleteArea = [](const TopoDS_Face& face, const occ::handle<Poly_Triangulation>& tri) -> double {
    if (tri->NbTriangles() >= tri->NbNodes() - 2)
      return 0.0;
    try {
      GProp_GProps props;
      BRepGProp::SurfaceProperties(face, props);
      const double exact = std::abs(props.Mass());
      if (exact < 1e-6)
        return 0.0;
      double area = 0.0;
      for (int t = 1; t <= tri->NbTriangles(); ++t) {
        int a, b, c;
        tri->Triangle(t).Get(a, b, c);
        const gp_Pnt pa = tri->Node(a), pb = tri->Node(b), pc = tri->Node(c);
        area += 0.5 * gp_Vec(pa, pb).Crossed(gp_Vec(pa, pc)).Magnitude();
      }
      return (area < 0.9 * exact || area > 1.1 * exact) ? exact : 0.0;
    } catch (const Standard_Failure&) {
      return 0.0;
    }
  };
  auto noteIncomplete = [&](const TopoDS_Face& face, const occ::handle<Poly_Triangulation>& tri) {
    const double area = incompleteArea(face, tri);
    if (area > 0.0) {
      ++md.facesIncomplete;
      md.incompleteArea += area;
    }
  };
  // BRepMesh leaves some valid faces without triangles (closed conical faces written by Autodesk
  // products with the Watson triangulator, many small faces with Delabella; see REPORT.md). Such a
  // face is retried on a private deep copy, so nothing shared with other threads is touched:
  //   0: the other triangulator, same parameters
  //   1, 2: split along the seam (ShapeUpgrade_ShapeDivideClosed), Watson, then Delabella
  //   3, 4: a quarter of the deflection, 5, 6: four times the deflection (Watson, then Delabella)
  // Returns true when triangles were appended.
  auto retryFace = [&](const TopoDS_Face& face) -> bool {
    if (md.retryDeflection <= 0.0)
      return false;
    const IMeshTools_MeshAlgoType otherAlgo = md.mainAlgo == IMeshTools_MeshAlgoType_Watson ? IMeshTools_MeshAlgoType_Delabella : IMeshTools_MeshAlgoType_Watson;
    struct Attempt {
      bool split;
      IMeshTools_MeshAlgoType algo;
      double factor;
    };
    const Attempt attempts[] = {{false, otherAlgo, 1.0},
                                {true, IMeshTools_MeshAlgoType_Watson, 1.0},
                                {true, IMeshTools_MeshAlgoType_Delabella, 1.0},
                                {false, IMeshTools_MeshAlgoType_Watson, 0.25},
                                {false, IMeshTools_MeshAlgoType_Delabella, 0.25},
                                {false, IMeshTools_MeshAlgoType_Watson, 4.0},
                                {false, IMeshTools_MeshAlgoType_Delabella, 4.0}};
    bool splittable = true;
    for (const Attempt& at : attempts) {
      if (at.split && !splittable)
        continue;
      try {
        TopoDS_Shape work = BRepBuilderAPI_Copy(face, true, false).Shape();
        if (at.split) {
          ShapeUpgrade_ShapeDivideClosed divide(work);
          divide.SetNbSplitPoints(1);
          if (!divide.Perform()) {
            splittable = false; // not a closed surface: nothing was split
            continue;
          }
          work = divide.Result();
        }
        BRepTools::Clean(work);
        IMeshTools_Parameters mp;
        mp.Deflection = md.retryDeflection * at.factor;
        mp.Angle = md.retryAngle;
        mp.Relative = md.retryRelative;
        mp.InParallel = false;
        mp.MeshAlgo = at.algo;
        BRepMesh_IncrementalMesh mesher(work, mp);
        bool any = false;
        for (TopExp_Explorer ex(work, TopAbs_FACE); ex.More(); ex.Next()) {
          const TopoDS_Face& piece = TopoDS::Face(ex.Current());
          TopLoc_Location loc;
          const occ::handle<Poly_Triangulation> tri = BRep_Tool::Triangulation(piece, loc);
          if (!tri.IsNull() && tri->NbTriangles() > 0) {
            noteIncomplete(piece, tri);
            appendTriangulation(piece, tri, loc);
            any = true;
          }
        }
        if (any)
          return true;
      } catch (const Standard_Failure&) {
      }
    }
    return false;
  };

  // A face that BRepMesh left empty, half done, folded or with other points than the face next to it is made again from the
  // points on its edges (fill.h). That comes before retryFace, whose own points on the edges do not fit those of the others.
  fill::Neighbours neighbours;
  if (wantEdges || md.retryDeflection > 0.0)
    TopExp::MapShapesAndUniqueAncestors(shape, TopAbs_EDGE, TopAbs_FACE, neighbours);
  std::optional<fill::Rims> rims;
  if (md.retryDeflection > 0.0)
    rims.emplace(neighbours, md.retryDeflection, md.retryAngle);
  std::vector<char> done(size_t(faceMap.Extent()) + 1);
  auto wholeFace = [&](const TopoDS_Face& face) {
    if (!rims)
      return true;
    try {
      return fill::whole(face, *rims);
    } catch (const Standard_Failure&) {
      return false;
    }
  };
  auto fillFace = [&](const TopoDS_Face& face) -> bool {
    if (!rims)
      return false;
    const auto made = [&](const TopoDS_Face& one) -> fill::Made {
      try {
        fill::Made m = fill::face(one, *rims, md.retryDeflection);
        if (m.triangles.IsNull())
          return {};
        // Small and narrow faces are hardly more than their edges, so the area says little there.
        const double small = 100 * md.retryDeflection * md.retryDeflection, near_edges = 0.5 * m.rim * md.retryDeflection;
        const GeomAbs_SurfaceType kind = BRepAdaptor_Surface(one, false).GetType();
        if ((kind == GeomAbs_Plane || kind == GeomAbs_Cylinder || kind == GeomAbs_Cone) && m.folded <= 0.1 * m.area + near_edges)
          return m; // the exact area is wrong where the edges of the file cross, and here it is not needed
        GProp_GProps props;
        BRepGProp::SurfaceProperties(one, props);
        const double exact = std::abs(props.Mass());
        return std::max(exact, m.area) <= small || std::abs(m.area - exact) <= 0.1 * exact + near_edges ? m : fill::Made{};
      } catch (const Standard_Failure&) {
        return {};
      }
    };
    fill::Made m = made(face);
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More() && m.triangles.IsNull(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      const NCollection_List<TopoDS_Shape>* both = neighbours.Seek(edge);
      if (!both || both->Extent() != 2 || !onlyDivides(edge, *both))
        continue;
      const TopoDS_Face& other = TopoDS::Face(both->First().IsSame(face) ? both->Last() : both->First());
      const int number = faceMap.FindIndex(other);
      if (number < 1 || done[size_t(number)] || wholeFace(other) || !made(other).triangles.IsNull())
        continue;
      try {
        m = fill::pair(face, other, *rims, md.retryDeflection);
      } catch (const Standard_Failure&) {
        m = {};
      }
      if (!m.triangles.IsNull())
        done[size_t(number)] = 1; // it has no triangles of its own
    }
    if (m.triangles.IsNull())
      return false;
    if (m.triangles->NbTriangles() > 0)
      appendTriangulation(m.reversed ? TopoDS::Face(face.Reversed()) : face, m.triangles, face.Location(), true);
    return true;
  };

  for (int fi = 1; fi <= faceMap.Extent(); ++fi) {
    const TopoDS_Face& face = TopoDS::Face(faceMap(fi));
    ocb_face_range range{};
    range.first_index = uint32_t(md.idx.size());
    range.first_vertex = uint32_t(md.pos.size() / 3);
    XCAFPrs_Style st;
    if (faceStyles.Find(face, st))
      range.has_color = styleColor(st, range.rgba) ? 1u : 0u;

    TopLoc_Location loc;
    const occ::handle<Poly_Triangulation> tri = BRep_Tool::Triangulation(face, loc);
    const bool some = !tri.IsNull() && tri->NbTriangles() > 0;
    const bool with_other = done[size_t(fi)] != 0;
    done[size_t(fi)] = 1;
    if (with_other) {
      ++md.facesRepaired;
    } else if (some && wholeFace(face)) {
      appendTriangulation(face, tri, loc);
    } else if (fillFace(face)) {
      ++md.facesRepaired;
    } else if (some) {
      noteIncomplete(face, tri);
      appendTriangulation(face, tri, loc);
    } else if (retryFace(face)) {
      ++md.facesRepaired;
    } else {
      double exact = 0.0;
      try {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        exact = std::abs(props.Mass());
      } catch (const Standard_Failure&) {
        exact = 0.0;
      }
      if (exact < 1e-6) {
        ++md.facesDegenerate; // zero-area face in the file: nothing to draw
      } else {
        ++md.facesNoMesh;
        md.noMeshArea += exact;
      }
    }
    range.index_count = uint32_t(md.idx.size()) - range.first_index;
    range.vertex_count = uint32_t(md.pos.size() / 3) - range.first_vertex;
    md.faces.push_back(range);
  }

  if (wantEdges) {
    const fill::Neighbours& edgeMap = neighbours;
    md.edgeOff.reserve(size_t(edgeMap.Extent()) + 1);
    md.edgeOff.push_back(0);
    for (int ei = 1; ei <= edgeMap.Extent(); ++ei) {
      const TopoDS_Edge& edge = TopoDS::Edge(edgeMap.FindKey(ei));
      if (BRep_Tool::Degenerated(edge) || onlyDivides(edge, edgeMap(ei)))
        continue;
      TopLoc_Location loc;
      occ::handle<Poly_PolygonOnTriangulation> pot;
      occ::handle<Poly_Triangulation> tri;
      BRep_Tool::PolygonOnTriangulation(edge, pot, tri, loc);
      size_t added = 0;
      if (rims) { // the points that the triangles have, also where faces were made again
        try {
          for (const gp_Pnt& p : rims->of(edge).points) {
            md.edgePts.insert(md.edgePts.end(), {float(p.X()), float(p.Y()), float(p.Z())});
            grow(p);
            ++added;
          }
        } catch (const Standard_Failure&) { // an edge without a usable curve
        }
      } else if (!pot.IsNull() && !tri.IsNull()) {
        const gp_Trsf trsf = loc.Transformation();
        const bool identity = loc.IsIdentity();
        for (int k = 1; k <= pot->NbNodes(); ++k) {
          const int node = pot->Node(k);
          if (node < 1 || node > tri->NbNodes())
            continue;
          gp_Pnt p = tri->Node(node);
          if (!identity)
            p.Transform(trsf);
          md.edgePts.push_back(float(p.X()));
          md.edgePts.push_back(float(p.Y()));
          md.edgePts.push_back(float(p.Z()));
          grow(p);
          ++added;
        }
      } else {
        const occ::handle<Poly_Polygon3D> poly = BRep_Tool::Polygon3D(edge, loc);
        if (!poly.IsNull()) {
          const gp_Trsf trsf = loc.Transformation();
          const bool identity = loc.IsIdentity();
          for (int k = 1; k <= poly->NbNodes(); ++k) {
            gp_Pnt p = poly->Nodes()(k);
            if (!identity)
              p.Transform(trsf);
            md.edgePts.push_back(float(p.X()));
            md.edgePts.push_back(float(p.Y()));
            md.edgePts.push_back(float(p.Z()));
            grow(p);
            ++added;
          }
        }
      }
      if (added >= 2) {
        md.edgeOff.push_back(uint32_t(md.edgePts.size() / 3));
        ++md.edges;
      } else {
        md.edgePts.resize(size_t(md.edgeOff.back()) * 3);
      }
    }
  } else {
    md.edgeOff.push_back(0);
  }

  if (exactProps) {
    GProp_GProps sp, vp;
    BRepGProp::SurfaceProperties(shape, sp);
    md.exArea = sp.Mass();
    if (md.solids > 0) {
      BRepGProp::VolumeProperties(shape, vp);
      md.exVol = vp.Mass();
    }
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box, false, false);
    if (!box.IsVoid()) {
      box.Get(md.exMin[0], md.exMin[1], md.exMin[2], md.exMax[0], md.exMax[1], md.exMax[2]);
      md.hasExact = true;
    }
  }
}

struct ExtractFunctor {
  std::vector<MeshData>* meshes;
  bool edges, exact;
  Progress* progress;
  std::atomic<int>* done;
  void operator()(int i) const {
    if (progress->Cancelled())
      return;
    extractMesh((*meshes)[size_t(i)], edges, exact);
    const int d = done->fetch_add(1) + 1;
    progress->Report(OCB_PHASE_EXTRACT, double(d) / double(meshes->size()), false);
  }
};

// ------------------------------------------------------------------------------------------------
// The import itself. Throws; the callers translate exceptions into status codes.
// ------------------------------------------------------------------------------------------------
// A process that is ended while it reads an IGES file leaves the copy of it behind.
void removeOldCopies(const wchar_t* dir) {
  std::wstring base = dir;
  if (!base.empty() && base.back() != L'\\')
    base += L'\\';
  FILETIME t;
  GetSystemTimeAsFileTime(&t);
  const unsigned long long hour = 36000000000ull, now = (unsigned long long)t.dwHighDateTime << 32 | t.dwLowDateTime;
  WIN32_FIND_DATAW d;
  const HANDLE h = FindFirstFileW((base + L"ocb*.tmp").c_str(), &d);
  if (h == INVALID_HANDLE_VALUE)
    return;
  do {
    const unsigned long long written = (unsigned long long)d.ftLastWriteTime.dwHighDateTime << 32 | d.ftLastWriteTime.dwLowDateTime;
    if ((d.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0 && written + hour < now)
      DeleteFileW((base + d.cFileName).c_str());
  } while (FindNextFileW(h, &d));
  FindClose(h);
}

int importImpl(const char* data, size_t size, const wchar_t* pathForIges, const ocb_options& opt, ocb_model& model) {
  installMessenger();
  if ((opt.flags & OCB_FLAG_TRANSLATE_SEH) != 0) {
    static std::once_flag once;
    std::call_once(once, [] { OSD::SetSignal(false); });
  }

  Sniff kind = opt.format == OCB_FORMAT_STEP ? Sniff::Step : opt.format == OCB_FORMAT_IGES ? Sniff::Iges : sniff(data, size);
  if (kind == Sniff::Unknown) {
    model.error = "not a STEP (ISO-10303-21) or IGES file";
    return OCB_E_FORMAT;
  }
  model.info.format = kind == Sniff::Step ? OCB_FORMAT_STEP : OCB_FORMAT_IGES;

  const unsigned codePage = codePageOf(data, size, kind == Sniff::Iges);
  occ::handle<Progress> progress = new Progress(opt.progress, opt.progress_user);
  occ::handle<TDocStd_Document> doc = new TDocStd_Document(TCollection_ExtendedString("BinXCAF"));
  XCAFDoc_DocumentTool::Set(doc->Main());
  XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);

  // ---- read (parse) ----------------------------------------------------------------------------
  double t0 = now();
  progress->SetPhase(OCB_PHASE_READ);
  bool transferred = false;
  if (kind == Sniff::Step) {
    STEPCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(true);
    reader.SetLayerMode(true);
    reader.SetPropsMode(false);
    reader.SetGDTMode(false);
    reader.SetMatMode(true);
    reader.SetViewMode(false);
    reader.SetSHUOMode(false);
    reader.SetMetaMode(false);
    reader.SetProductMetaMode(false);
    if ((opt.flags & OCB_FLAG_NO_HEALING) != 0)
      reader.SetShapeProcessFlags(ShapeProcess::OperationsFlags());

    Interface_Static::SetIVal("read.step.codepage", Resource_FormatType_iso8859_1); // see labelName()

    MemBuf buf(data, size, progress.get());
    std::istream stream(&buf);
    const IFSelect_ReturnStatus rs = reader.ReadStream("model.stp", stream);
    if (progress->Cancelled())
      return OCB_E_CANCELLED;
    if (rs != IFSelect_RetDone) {
      if (model.error.empty())
        model.error = "STEP syntax error or no entities";
      return OCB_E_FORMAT;
    }
    progress->Report(OCB_PHASE_READ, 1.0, true);

    const occ::handle<StepData_StepModel> stepModel = occ::down_cast<StepData_StepModel>(reader.ChangeReader().Model());
    if (!stepModel.IsNull()) {
      model.info.entity_count = uint64_t(stepModel->NbEntities());
      if (stepModel->HasHeaderEntity(STANDARD_TYPE(HeaderSection_FileSchema))) {
        const occ::handle<HeaderSection_FileSchema> fs =
          occ::down_cast<HeaderSection_FileSchema>(stepModel->HeaderEntity(STANDARD_TYPE(HeaderSection_FileSchema)));
        if (!fs.IsNull() && fs->NbSchemaIdentifiers() > 0 && !fs->SchemaIdentifiersValue(1).IsNull())
          model.schema = fs->SchemaIdentifiersValue(1)->ToCString();
      }
      neutralizeExternalReferences(stepModel, model.info.external_file_ref_count);
    }
    NCollection_Sequence<TCollection_AsciiString> lenNames, angNames, solNames;
    reader.ChangeReader().FileUnits(lenNames, angNames, solNames);
    for (NCollection_Sequence<TCollection_AsciiString>::Iterator it(lenNames); it.More() && model.unitName.empty(); it.Next())
      model.unitName = it.Value().ToCString();
    if (model.unitName.empty() && !stepModel.IsNull())
      model.unitName = lengthUnitFromModel(stepModel); // FileUnits() gave nothing (seen on NIST AP242 files)
    model.info.seconds_read = now() - t0;

    // ---- transfer ------------------------------------------------------------------------------
    t0 = now();
    progress->SetPhase(OCB_PHASE_TRANSFER);
    transferred = reader.Transfer(doc, progress->Start());
    if (!stepModel.IsNull())
      model.info.file_unit_to_mm = 0.0; // filled below from the unit name
    const occ::handle<XSControl_WorkSession> ws = reader.Reader().WS();
    if (!ws.IsNull() && !ws->TransferReader().IsNull() && !ws->TransferReader()->TransientProcess().IsNull()) {
      Interface_CheckIterator checks = ws->TransferReader()->TransientProcess()->CheckList(false);
      for (checks.Start(); checks.More(); checks.Next()) {
        const occ::handle<Interface_Check>& ch = checks.Value();
        if (ch->NbFails() > 0)
          ++model.info.transfer_fail_count;
        if (ch->NbWarnings() > 0)
          ++model.info.transfer_warning_count;
      }
    }
    model.info.seconds_transfer = now() - t0;
  } else {
    // OCCT 8.0.2 has no IGES stream reader (IGESSelect_WorkLibrary does not implement ReadStream),
    // so IGES needs a real file. For in-memory input a temporary file is written first.
    std::wstring tempPath;
    std::string utf8Path;
    if (pathForIges != nullptr) {
      utf8Path = wideToUtf8(pathForIges);
    } else {
      wchar_t dir[MAX_PATH + 1] = L"";
      if (opt.temp_dir != nullptr)
        wcsncpy_s(dir, opt.temp_dir, _TRUNCATE);
      else
        GetTempPathW(MAX_PATH, dir);
      removeOldCopies(dir);
      wchar_t name[MAX_PATH + 1] = L"";
      if (GetTempFileNameW(dir, L"ocb", 0, name) == 0) {
        model.error = "cannot create a temporary file for IGES data";
        return OCB_E_IO;
      }
      tempPath = name;
      HANDLE h = CreateFileW(name, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_TEMPORARY, nullptr);
      bool ok = h != INVALID_HANDLE_VALUE;
      size_t off = 0;
      while (ok && off < size) {
        DWORD wrote = 0;
        const DWORD chunk = DWORD(std::min<size_t>(size - off, size_t(1) << 26));
        ok = WriteFile(h, data + off, chunk, &wrote, nullptr) != 0 && wrote == chunk;
        off += wrote;
      }
      if (h != INVALID_HANDLE_VALUE)
        CloseHandle(h);
      if (!ok) {
        DeleteFileW(name);
        model.error = "cannot write the temporary file for IGES data";
        return OCB_E_IO;
      }
      utf8Path = wideToUtf8(name);
    }
    struct TempGuard {
      std::wstring p;
      ~TempGuard() {
        if (!p.empty())
          DeleteFileW(p.c_str());
      }
    } guard{tempPath};

    IGESCAFControl_Reader reader;
    reader.SetColorMode(true);
    reader.SetNameMode(true);
    reader.SetLayerMode(true);
    if ((opt.flags & OCB_FLAG_NO_HEALING) != 0)
      reader.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
    const IFSelect_ReturnStatus rs = reader.ReadFile(utf8Path.c_str());
    if (!tempPath.empty()) // everything is in memory now
      DeleteFileW(tempPath.c_str());
    if (rs != IFSelect_RetDone) {
      if (model.error.empty())
        model.error = "IGES syntax error or no entities";
      return OCB_E_FORMAT;
    }
    progress->Report(OCB_PHASE_READ, 1.0, true);
    const occ::handle<IGESData_IGESModel> igesModel = occ::down_cast<IGESData_IGESModel>(reader.Model());
    if (!igesModel.IsNull()) {
      model.info.entity_count = uint64_t(igesModel->NbEntities());
      const IGESData_GlobalSection& gs = igesModel->GlobalSection();
      // IGES unit flag (global parameter 14)
      static const double flagToMm[12] = {0.0, 25.4, 1.0, 0.0, 304.8, 1609344.0, 1000.0, 1.0e6, 0.0254, 0.001, 10.0, 2.54e-5};
      const int flag = gs.UnitFlag();
      if (flag >= 1 && flag <= 11)
        model.info.file_unit_to_mm = flagToMm[flag];
      if (!gs.UnitName().IsNull())
        model.unitName = gs.UnitName()->ToCString();
      model.schema = "IGES";
    }
    model.info.seconds_read = now() - t0;
    t0 = now();
    progress->SetPhase(OCB_PHASE_TRANSFER);
    transferred = reader.Transfer(doc, progress->Start());
    model.info.seconds_transfer = now() - t0;
  }
  if (progress->Cancelled())
    return OCB_E_CANCELLED;
  if (model.info.file_unit_to_mm == 0.0 && !model.unitName.empty()) {
    std::string u = model.unitName;
    std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    static const struct { const char* key; double mm; } table[] = {
      {"millim", 1.0}, {"centim", 10.0}, {"decim", 100.0}, {"microm", 0.001}, {"micron", 0.001}, {"nanom", 1e-6}, {"kilom", 1e6},
      {"inch", 25.4}, {"foot", 304.8}, {"feet", 304.8}, {"mil", 0.0254}, {"metre", 1000.0}, {"meter", 1000.0}};
    for (const auto& e : table)
      if (u.find(e.key) != std::string::npos) {
        model.info.file_unit_to_mm = e.mm;
        break;
      }
  }

  // ---- product structure -----------------------------------------------------------------------
  const occ::handle<XCAFDoc_ShapeTool> shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  NCollection_Sequence<TDF_Label> roots;
  shapeTool->GetFreeShapes(roots);
  model.info.root_count = uint32_t(roots.Length());
  if (!transferred || roots.IsEmpty()) {
    if (model.error.empty())
      model.error = "no shape could be transferred";
    return OCB_E_EMPTY;
  }

  NCollection_DataMap<TDF_Label, int> meshOfLabel;
  std::vector<int> stack; // node index per depth
  for (XCAFPrs_DocumentExplorer it(doc, roots, XCAFPrs_DocumentExplorerFlags_None); it.More(); it.Next()) {
    const XCAFPrs_DocumentNode& dn = it.Current();
    const int depth = it.CurrentDepth();
    NodeData nd;
    nd.depth = uint32_t(depth);
    nd.parent = depth > 0 && size_t(depth) <= stack.size() ? stack[size_t(depth - 1)] : -1;
    toMatrix(dn.LocalTrsf.Transformation(), nd.local);
    toMatrix(dn.Location.Transformation(), nd.world);
    nd.product = labelName(dn.RefLabel, codePage);
    nd.name = labelName(dn.Label, codePage);
    // XCAF names a component without a name of its own "=>[0:1:1:2]" (the label it refers to)
    if (nd.name.empty() || nd.name.compare(0, 3, "=>[") == 0)
      nd.name = nd.product;
    nd.hasColor = styleColor(dn.Style, nd.rgba);
    nd.visible = dn.Style.IsVisible();
    if (!dn.IsAssembly) {
      int meshIndex = -1;
      if (!meshOfLabel.Find(dn.RefLabel, meshIndex)) {
        TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(dn.RefLabel);
        if (!shape.IsNull()) {
          meshIndex = int(model.meshes.size());
          model.meshes.emplace_back();
          MeshData& md = model.meshes.back();
          md.shape = shape;
          md.label = dn.RefLabel;
          md.name = nd.product;
        }
        meshOfLabel.Bind(dn.RefLabel, meshIndex);
      }
      nd.mesh = meshIndex;
    }
    const int index = int(model.nodes.size());
    model.nodes.push_back(std::move(nd));
    if (stack.size() <= size_t(depth))
      stack.resize(size_t(depth) + 1);
    stack[size_t(depth)] = index;
  }
  if (model.meshes.empty()) {
    model.error = "the file contains product structure but no geometry";
    return OCB_E_EMPTY;
  }

  // ---- join loose surfaces ---------------------------------------------------------------------
  t0 = now();
  if ((opt.flags & OCB_FLAG_JOIN_FACES) != 0 && model.schema == "IGES") {
    Message_ProgressScope scope(progress->Start(), "join", double(model.meshes.size()));
    std::vector<Message_ProgressRange> ranges;
    for (size_t i = 0; i < model.meshes.size(); ++i)
      ranges.push_back(scope.Next());
    OSD_Parallel::For(0, int(model.meshes.size()), [&](int i) {
      if (!progress->Cancelled())
        joinFaces(model.meshes[size_t(i)], ranges[size_t(i)]);
    }, (opt.flags & OCB_FLAG_PARALLEL_MESH) == 0);
    if (progress->Cancelled())
      return OCB_E_CANCELLED;
  }
  model.info.seconds_transfer += now() - t0;

  // ---- mesh ------------------------------------------------------------------------------------
  t0 = now();
  double deflection = opt.linear_deflection;
  const bool relative = (opt.flags & OCB_FLAG_RELATIVE_DEFLECTION) != 0;
  if ((opt.flags & OCB_FLAG_NO_MESH) == 0) {
    progress->SetPhase(OCB_PHASE_MESH);
    BRep_Builder builder;
    TopoDS_Compound all;
    builder.MakeCompound(all);
    for (const MeshData& md : model.meshes)
      builder.Add(all, md.shape);

    if (deflection <= 0.0) {
      // automatic: 0.1 % of the diagonal of the whole assembly (geometry boxes of the prototypes
      // placed by their instances; cheap, no triangulation needed)
      std::vector<Bnd_Box> boxes(model.meshes.size());
      for (size_t i = 0; i < model.meshes.size(); ++i)
        BRepBndLib::Add(model.meshes[i].shape, boxes[i], false);
      Bnd_Box world;
      for (const NodeData& nd : model.nodes) {
        if (nd.mesh < 0 || boxes[size_t(nd.mesh)].IsVoid())
          continue;
        gp_Trsf t;
        t.SetValues(nd.world[0], nd.world[4], nd.world[8], nd.world[12], nd.world[1], nd.world[5], nd.world[9], nd.world[13],
                    nd.world[2], nd.world[6], nd.world[10], nd.world[14]);
        world.Add(boxes[size_t(nd.mesh)].Transformed(t));
      }
      double diag = 0.0;
      if (!world.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        world.Get(x0, y0, z0, x1, y1, z1);
        diag = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
      }
      const double factor = opt.linear_deflection < 0.0 ? -opt.linear_deflection : 0.001;
      deflection = diag > 0.0 ? diag * factor : 0.1;
    }
    IMeshTools_Parameters mp;
    mp.Deflection = deflection;
    mp.Angle = opt.angular_deflection > 0.0 ? opt.angular_deflection : 0.35;
    mp.Relative = relative;
    mp.InParallel = (opt.flags & OCB_FLAG_PARALLEL_MESH) != 0;
    if (opt.min_size > 0.0)
      mp.MinSize = opt.min_size;
    else if (opt.min_size < 0.0)
      mp.MinSize = Precision::Confusion();
    // else: left at -1, BRepMesh then uses 0.1 x deflection
    // Always set explicitly: with IMeshTools_MeshAlgoType_DEFAULT OCCT would read the environment
    // variable CSF_MeshAlgo.
    // OCB_MESH_ALGO_AUTO = Delabella: over the 45 test files it needs a fifth of Watson's meshing time
    // and never stalled, while Watson spent minutes inside single helical faces (REPORT.md, section 3).
    // Delabella leaves more small faces empty; the per-face retry in extractMesh() fills them.
    mp.MeshAlgo = opt.mesh_algo == OCB_MESH_ALGO_WATSON ? IMeshTools_MeshAlgoType_Watson : IMeshTools_MeshAlgoType_Delabella;
    mp.InternalVerticesMode = true;
    mp.ControlSurfaceDeflection = true;
    mp.CleanModel = true;
    if (mp.InParallel && opt.mesh_threads > 0) {
      OSD_ThreadPool::DefaultPool(int(opt.mesh_threads)); // only effective on the first call in a process
    }
    BRepMesh_IncrementalMesh mesher;
    mesher.SetShape(all);
    mesher.ChangeParameters() = mp;
    mesher.Perform(progress->Start());
    if (progress->Cancelled())
      return OCB_E_CANCELLED;
    for (MeshData& md : model.meshes) {
      md.retryDeflection = mp.Deflection;
      md.retryAngle = mp.Angle;
      md.retryRelative = mp.Relative;
      md.mainAlgo = mp.MeshAlgo;
    }
  }
  model.info.linear_deflection_used = deflection;
  model.info.seconds_mesh = now() - t0;

  // ---- extract ---------------------------------------------------------------------------------
  t0 = now();
  progress->SetPhase(OCB_PHASE_EXTRACT);
  {
    std::atomic<int> done{0};
    ExtractFunctor fn{&model.meshes, (opt.flags & OCB_FLAG_NO_EDGES) == 0, (opt.flags & OCB_FLAG_EXACT_PROPS) != 0, progress.get(), &done};
    OSD_Parallel::For(0, int(model.meshes.size()), fn, (opt.flags & OCB_FLAG_PARALLEL_MESH) == 0 || model.meshes.size() < 2);
  }
  if (progress->Cancelled())
    return OCB_E_CANCELLED;

  bool first = true;
  ocb_info& info = model.info;
  for (MeshData& md : model.meshes) {
    md.shape.Nullify();
    md.label = TDF_Label();
    info.triangle_count += md.idx.size() / 3;
    info.vertex_count += md.pos.size() / 3;
    info.face_count += md.faces.size();
    info.face_no_mesh_count += md.facesNoMesh;
    info.face_repaired_count += md.facesRepaired;
    info.face_incomplete_count += md.facesIncomplete;
    info.face_degenerate_count += md.facesDegenerate;
    info.face_no_mesh_area += md.noMeshArea;
    info.face_incomplete_area += md.incompleteArea;
    info.edge_count += md.edges;
    for (const ocb_face_range& f : md.faces)
      info.colored_face_count += f.has_color;
  }
  for (const NodeData& nd : model.nodes) {
    info.colored_node_count += nd.hasColor ? 1u : 0u;
    if (nd.mesh < 0)
      continue;
    ++info.instance_count;
    const MeshData& md = model.meshes[size_t(nd.mesh)];
    info.instanced_triangle_count += md.idx.size() / 3;
    if (md.pos.empty() && md.edgePts.empty())
      continue;
    for (int corner = 0; corner < 8; ++corner) {
      const double p[3] = {(corner & 1) ? md.bmax[0] : md.bmin[0], (corner & 2) ? md.bmax[1] : md.bmin[1], (corner & 4) ? md.bmax[2] : md.bmin[2]};
      for (int k = 0; k < 3; ++k) {
        const double v = nd.world[k] * p[0] + nd.world[4 + k] * p[1] + nd.world[8 + k] * p[2] + nd.world[12 + k];
        if (first || v < info.bbox_min[k])
          info.bbox_min[k] = v;
        if (first || v > info.bbox_max[k])
          info.bbox_max[k] = v;
      }
      first = false;
    }
  }
  info.mesh_count = uint32_t(model.meshes.size());
  info.node_count = uint32_t(model.nodes.size());
  info.seconds_extract = now() - t0;
  progress->Report(OCB_PHASE_EXTRACT, 1.0, true);
  return OCB_OK;
}

int importGuarded(const char* data, size_t size, const wchar_t* pathForIges, const ocb_options& opt, ocb_model& model) {
  struct LogScope {
    explicit LogScope(std::string* s) { t_log = s; }
    ~LogScope() { t_log = nullptr; }
  } logScope(&model.error);
  try {
    return importImpl(data, size, pathForIges, opt, model);
  } catch (const Standard_OutOfMemory&) {
    model.error = "out of memory";
    return OCB_E_NO_MEMORY;
  } catch (const std::bad_alloc&) {
    model.error = "out of memory";
    return OCB_E_NO_MEMORY;
  } catch (const Standard_Failure& e) {
    model.error = std::string("OCCT exception ") + e.ExceptionType() + ": " + (e.what() != nullptr ? e.what() : "");
    return OCB_E_INTERNAL;
  } catch (const std::exception& e) {
    model.error = std::string("C++ exception: ") + e.what();
    return OCB_E_INTERNAL;
  }
}

// Structured exceptions (access violation, stack overflow, ...) must not leave the DLL either.
// This function contains no C++ objects that need unwinding, as __try requires.
int importSeh(const char* data, size_t size, const wchar_t* pathForIges, const ocb_options* opt, ocb_model* model, DWORD* code) {
  __try {
    return importGuarded(data, size, pathForIges, *opt, *model);
  } __except (*code = GetExceptionCode(), (*code == EXCEPTION_BREAKPOINT || *code == EXCEPTION_SINGLE_STEP) ? EXCEPTION_CONTINUE_SEARCH
                                                                                                         : EXCEPTION_EXECUTE_HANDLER) {
    if (*code == EXCEPTION_STACK_OVERFLOW)
      _resetstkoflw();
    return OCB_E_CRASH;
  }
}

int openCommon(const char* data, size_t size, const wchar_t* pathForIges, const ocb_options* optIn, ocb_model** out) {
  if (out == nullptr)
    return OCB_E_ARGUMENT;
  *out = nullptr;
  ocb_options opt;
  ocb_default_options(&opt);
  if (optIn != nullptr) {
    if (optIn->struct_size != sizeof(ocb_options))
      return OCB_E_ARGUMENT;
    opt = *optIn;
  }
  if (data == nullptr || size == 0)
    return size == 0 ? OCB_E_FORMAT : OCB_E_ARGUMENT;
  ocb_model* model = new (std::nothrow) ocb_model();
  if (model == nullptr)
    return OCB_E_NO_MEMORY;
  model->info.struct_size = sizeof(ocb_info);
  DWORD code = 0;
  const int status = importSeh(data, size, pathForIges, &opt, model, &code);
  if (status == OCB_E_CRASH) {
    char text[64];
    sprintf_s(text, "hardware exception 0x%08lX", static_cast<unsigned long>(code));
    // the model may be half-built; do not touch its containers, leak it deliberately
    ocb_model* failed = new (std::nothrow) ocb_model();
    if (failed != nullptr)
      failed->error = text;
    *out = failed;
    return status;
  }
  model->ok = status == OCB_OK;
  if (status != OCB_OK) {
    model->meshes.clear();
    model->nodes.clear();
  }
  model->info.schema = model->schema.c_str();
  model->info.file_unit_name = model->unitName.c_str();
  *out = model;
  return status;
}

} // namespace

// ------------------------------------------------------------------------------------------------
// C interface
// ------------------------------------------------------------------------------------------------
extern "C" {

OCB_API uint32_t OCB_CALL ocb_api_version(void) { return OCB_API_VERSION; }
OCB_API const char* OCB_CALL ocb_occt_version(void) { return OCC_VERSION_COMPLETE; }

OCB_API void OCB_CALL ocb_default_options(ocb_options* opt) {
  if (opt == nullptr)
    return;
  std::memset(opt, 0, sizeof(*opt));
  opt->struct_size = sizeof(ocb_options);
  opt->flags = OCB_FLAG_PARALLEL_MESH;
  opt->format = OCB_FORMAT_AUTO;
  opt->linear_deflection = 0.0; // automatic
  opt->angular_deflection = 0.35;
}

OCB_API const char* OCB_CALL ocb_status_text(int status) {
  switch (status) {
    case OCB_OK: return "ok";
    case OCB_E_ARGUMENT: return "bad argument";
    case OCB_E_IO: return "file cannot be read";
    case OCB_E_FORMAT: return "not a readable STEP or IGES file";
    case OCB_E_EMPTY: return "no geometry in the file";
    case OCB_E_CANCELLED: return "cancelled";
    case OCB_E_NO_MEMORY: return "out of memory";
    case OCB_E_INTERNAL: return "geometry kernel error";
    case OCB_E_CRASH: return "geometry kernel crashed";
    default: return "unknown status";
  }
}

OCB_API int OCB_CALL ocb_open_memory(const void* data, size_t size, const ocb_options* opt, ocb_model** out) {
  return openCommon(static_cast<const char*>(data), size, nullptr, opt, out);
}

OCB_API int OCB_CALL ocb_open_file(const wchar_t* path, const ocb_options* opt, ocb_model** out) {
  if (out == nullptr || path == nullptr)
    return OCB_E_ARGUMENT;
  *out = nullptr;
  MappedFile file;
  if (!file.open(path))
    return OCB_E_IO;
  return openCommon(file.data, file.size, path, opt, out);
}

OCB_API void OCB_CALL ocb_close(ocb_model* model) {
  try {
    delete model;
  } catch (...) {
  }
}

OCB_API const char* OCB_CALL ocb_last_error(const ocb_model* model) { return model != nullptr ? model->error.c_str() : ""; }

OCB_API int OCB_CALL ocb_get_info(const ocb_model* model, ocb_info* info) {
  if (model == nullptr || info == nullptr || info->struct_size != sizeof(ocb_info) || !model->ok)
    return OCB_E_ARGUMENT;
  *info = model->info;
  return OCB_OK;
}

OCB_API int OCB_CALL ocb_get_mesh(const ocb_model* model, uint32_t index, ocb_mesh* mesh) {
  if (model == nullptr || mesh == nullptr || mesh->struct_size != sizeof(ocb_mesh) || !model->ok || index >= model->meshes.size())
    return OCB_E_ARGUMENT;
  const MeshData& md = model->meshes[index];
  std::memset(mesh, 0, sizeof(*mesh));
  mesh->struct_size = sizeof(ocb_mesh);
  mesh->vertex_count = uint32_t(md.pos.size() / 3);
  mesh->triangle_count = uint32_t(md.idx.size() / 3);
  mesh->face_count = uint32_t(md.faces.size());
  mesh->edge_count = md.edges;
  mesh->edge_point_count = uint32_t(md.edgePts.size() / 3);
  mesh->positions = md.pos.data();
  mesh->normals = md.nrm.data();
  mesh->indices = md.idx.data();
  mesh->faces = md.faces.data();
  mesh->edge_points = md.edgePts.data();
  mesh->edge_offsets = md.edgeOff.data();
  for (int k = 0; k < 3; ++k) {
    mesh->bbox_min[k] = md.bmin[k];
    mesh->bbox_max[k] = md.bmax[k];
    mesh->exact_bbox_min[k] = md.exMin[k];
    mesh->exact_bbox_max[k] = md.exMax[k];
  }
  mesh->name = md.name.c_str();
  mesh->solid_count = md.solids;
  mesh->face_no_mesh_count = md.facesNoMesh;
  mesh->face_repaired_count = md.facesRepaired;
  mesh->face_incomplete_count = md.facesIncomplete;
  mesh->has_exact = md.hasExact ? 1u : 0u;
  mesh->exact_area = md.exArea;
  mesh->exact_volume = md.exVol;
  return OCB_OK;
}

OCB_API int OCB_CALL ocb_get_node(const ocb_model* model, uint32_t index, ocb_node* node) {
  if (model == nullptr || node == nullptr || node->struct_size != sizeof(ocb_node) || !model->ok || index >= model->nodes.size())
    return OCB_E_ARGUMENT;
  const NodeData& nd = model->nodes[index];
  std::memset(node, 0, sizeof(*node));
  node->struct_size = sizeof(ocb_node);
  node->parent = nd.parent;
  node->mesh = nd.mesh;
  node->has_color = nd.hasColor ? 1u : 0u;
  std::memcpy(node->rgba, nd.rgba, sizeof(nd.rgba));
  std::memcpy(node->local, nd.local, sizeof(nd.local));
  std::memcpy(node->world, nd.world, sizeof(nd.world));
  node->name = nd.name.c_str();
  node->product_name = nd.product.c_str();
  node->depth = nd.depth;
  node->visible = nd.visible ? 1u : 0u;
  return OCB_OK;
}

} // extern "C"
