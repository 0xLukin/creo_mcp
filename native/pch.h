// pch.h - precompiled header for the native worker translation units.
//
// DEV-004: only stable third-party surfaces live here (C/C++ runtime, Windows SDK,
// Creo Toolkit headers and the bundled JSON library). Project implementation
// headers, generated constants and worker_core.h stay out so that editing them
// invalidates only the translation units that actually consume them.
#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <share.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <windows.h>
#include <ProToolkit.h>
#include <ProCore.h>
#include <ProView.h>
#include <ProSecdim.h>
#include <ProMdl.h>
#include <ProMdlUnits.h>
#include <ProModelitem.h>
#include <ProSolid.h>
#include <ProSolidBody.h>
#include <ProFeature.h>
#include <ProFeatType.h>
#include <ProSelection.h>
#include <ProElement.h>
#include <ProElemId.h>
#include <ProElempath.h>
#include <ProValue.h>
#include <ProReference.h>
#include <ProArray.h>
#include <ProExtrude.h>
#include <ProStdSection.h>
#include <ProSection.h>
#include <ProSecerror.h>
#include <Pro2dEntdef.h>
#include <ProSurface.h>
#include <ProGeomitem.h>
#include <ProGeomitemdata.h>
#include <ProSurfacedata.h>
#include <ProRound.h>
#include <ProHole.h>
#include <ProBodyOpts.h>
#include <ProUtil.h>
#include <ProWindows.h>
#include <ProDtmCrv.h>
#include <ProDtmPln.h>
#include <ProDtmAxis.h>
#include <ProAxis.h>
#include <ProRevolve.h>
#include <ProChamfer.h>
#include <ProShell.h>
#include <ProPattern.h>
#include <ProDimension.h>
#include <ProSecconstr.h>
#include <ProParameter.h>
#include <ProParamval.h>
#include <ProRelSet.h>
#include <ProContour.h>
#include <ProEdge.h>
#include <ProCurvedata.h>
#include <ProIntf3dExport.h>
#include <ProPart.h>
#include <ProCollect.h>
#include <ProCrvcollection.h>
#include <ProMirror.h>
#include <ProSweep.h>
#include <ProDraft.h>
#include <ProSrfcollection.h>
#include <ProSmtFlangeWall.h>
#include <ProSmtFlatWall.h>
#include <ProSmtBend.h>
#include <ProSmtRegularRip.h>
#include <ProSmtSplitArea.h>
#include <ProRegularUnbend.h>
#include <ProSmtBendBack.h>
#include <ProAsmcomp.h>
#include <ProAsmcomppath.h>
#include <ProSheetmetal.h>
#include <ProSmtDrvSurf.h>
#include <ProFlatSrf.h>
#include <ProDrawing.h>
#include <ProDrawingView.h>
#include <ProDtlnote.h>
#include <ProDtlattach.h>
#include <ProDwgtable.h>
#include <ProPDF.h>
#include <ProAnnotation.h>
#include <ProLayer.h>

#include "third_party/json.hpp"
