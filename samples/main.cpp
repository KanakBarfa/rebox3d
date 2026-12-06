// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER )
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#define _CRTDBG_MAP_ALLOC
// stdlib before crtdbg so the malloc->_malloc_dbg remap lands after the real prototype
#include <stdlib.h>
#include <crtdbg.h>
#endif

#include "gfx/debug_adapter.h"
#include "gfx/keycodes.h"
#include "gfx/renderer.h"
#include "gfx/text.h"
#include "host/gui.h"
#include "sample.h"
#include "sokol_app.h"
#include "sokol_glue.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/math_functions.h"
#include "gfx/draw.h"

#if defined( SOKOL_GLCORE )
#include <GL/gl.h>
#endif

#include <errno.h>
#include <memory>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>

#ifdef TRACY_ENABLE
#include <tracy/Tracy.hpp>
#else
#define FrameMark
#endif

#if defined( _WIN32 )
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
// clang-format off
#include <windows.h>
#include <timeapi.h> // timeBeginPeriod for fine sleep granularity
// clang-format on
#pragma comment( lib, "winmm.lib" ) // MSVC auto-link
#endif

static SampleContext s_context;
static int s_frame = 0;
static int s_frameLimit = -1;
static int s_sampleOverride = -1;
static int s_exitCode = 0;
static const char* s_captureDir = nullptr;
static const char* s_sampleName = nullptr;
static int s_windowWidth = 1920;
static int s_windowHeight = 1080;

#if defined( SOKOL_GLCORE )
// Write the composited framebuffer as a top-down PPM for offscreen encoding.
static bool CaptureFrame( int width, int height )
{
	if ( width <= 0 || height <= 0 || (size_t)width > SIZE_MAX / 4 / (size_t)height )
	{
		fprintf( stderr, "samples: invalid framebuffer size %dx%d for capture\n", width, height );
		return false;
	}

	const size_t rgbaStride = (size_t)width * 4;
	const size_t rgbStride = (size_t)width * 3;
	const size_t pathSize = strlen( s_captureDir ) + sizeof( "/frame_2147483647.ppm" );
	std::unique_ptr<unsigned char[]> pixels( new ( std::nothrow ) unsigned char[rgbaStride * (size_t)height] );
	std::unique_ptr<unsigned char[]> row( new ( std::nothrow ) unsigned char[rgbStride] );
	std::unique_ptr<char[]> path( new ( std::nothrow ) char[pathSize] );
	if ( pixels == nullptr || row == nullptr || path == nullptr )
	{
		fprintf( stderr, "samples: could not allocate capture buffers for frame %d (%dx%d)\n", s_frame, width, height );
		return false;
	}

	int pathLength = snprintf( path.get(), pathSize, "%s/frame_%05d.ppm", s_captureDir, s_frame );
	if ( pathLength < 0 || (size_t)pathLength >= pathSize )
	{
		fprintf( stderr, "samples: could not format capture path for frame %d in '%s'\n", s_frame, s_captureDir );
		return false;
	}

	glPixelStorei( GL_PACK_ALIGNMENT, 1 );
	glReadPixels( 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.get() );
	const GLenum error = glGetError();
	if ( error != GL_NO_ERROR )
	{
		fprintf( stderr, "samples: could not read framebuffer for '%s' (OpenGL error 0x%04x)\n", path.get(), error );
		return false;
	}

	FILE* file = fopen( path.get(), "wb" );
	if ( file == nullptr )
	{
		fprintf( stderr, "samples: could not open capture '%s': %s\n", path.get(), strerror( errno ) );
		return false;
	}

	bool success = fprintf( file, "P6\n%d %d\n255\n", width, height ) >= 0;
	for ( int y = height - 1; success && y >= 0; --y )
	{
		const unsigned char* src = pixels.get() + (size_t)y * rgbaStride;
		for ( size_t x = 0; x < (size_t)width; ++x )
		{
			row[3 * x + 0] = src[4 * x + 0];
			row[3 * x + 1] = src[4 * x + 1];
			row[3 * x + 2] = src[4 * x + 2];
		}
		success = fwrite( row.get(), 1, rgbStride, file ) == rgbStride;
	}

	if ( !success )
	{
		fprintf( stderr, "samples: could not write capture '%s': %s\n", path.get(), strerror( errno ) );
	}
	if ( fclose( file ) != 0 )
	{
		fprintf( stderr, "samples: could not close capture '%s': %s\n", path.get(), strerror( errno ) );
		return false;
	}
	return success;
}
#endif

static int CompareSamples( const void* a, const void* b )
{
	SampleEntry* entryA = (SampleEntry*)a;
	SampleEntry* entryB = (SampleEntry*)b;

	int result = strcmp( entryA->Category, entryB->Category );
	if ( result == 0 )
	{
		result = strcmp( entryA->Name, entryB->Name );
	}

	return result;
}

static void SortSamples()
{
	// Sorting reorders the table, so recover the replay viewer's slot by identity.
	SampleCreateFcn* replayFcn = ( g_replayIndex >= 0 ) ? g_sampleEntries[g_replayIndex].CreateFcn : nullptr;
	qsort( g_sampleEntries, g_sampleCount, sizeof( SampleEntry ), CompareSamples );
	if ( replayFcn != nullptr )
	{
		g_replayIndex = -1;
		for ( int i = 0; i < g_sampleCount; ++i )
		{
			if ( g_sampleEntries[i].CreateFcn == replayFcn )
			{
				g_replayIndex = i;
				break;
			}
		}
	}
}

static int FindSampleByName( const char* name )
{
	for ( int i = 0; i < g_sampleCount; ++i )
	{
		if ( strstr( g_sampleEntries[i].Name, name ) != nullptr )
		{
			return i;
		}
	}
	return -1;
}

// Single host UI callback fired from inside StartUIFrame: menu bar, panels, and
// the active sample's drawer.
static void OnDrawUI( void )
{
	DrawUI( &s_context );
}

static void OnInit( void )
{
#ifdef TRACY_ENABLE
	tracy::StartupProfiler();
#endif

#if defined( _WIN32 )
	timeBeginPeriod( 1 );
#endif
	const sg_environment env = sglue_environment();
	InitRenderer( &env );
	InitUI( &env, OnDrawUI );
	InitAdapter();

	constexpr float DEG = 3.14159265358979323846f / 180.0f;
	s_context.camera.SetFov( 50.0f * DEG );
	s_context.camera.SetClip( 0.1f, Camera::kViewDistance );

	s_context.Load();

	// First run with no settings opens with the controls window up.
	s_context.showControls = s_context.newUser;

	int cores = (int)std::thread::hardware_concurrency();
	s_context.workerCount = r3ClampInt( cores / 2, 1, 8 );
	s_context.windowWidth = sapp_width();
	s_context.windowHeight = sapp_height();

	// A first run with no settings opens straight into the replay viewer.
	int index = s_context.sampleIndex;
	if ( s_context.newUser && g_replayIndex >= 0 )
	{
		index = g_replayIndex;
	}

	// An explicit sample selection overrides the persisted one.
	if ( s_sampleOverride >= 0 && s_sampleOverride < g_sampleCount )
	{
		index = s_sampleOverride;
	}

	fprintf( stderr, "samples: selected '%s' (%d)\n", g_sampleEntries[index].Name, index );
	SelectSample( &s_context, index, false );
}

static void OnEvent( const sapp_event* e )
{
	//if ( e->type == SAPP_EVENTTYPE_KEY_DOWN || e->type == SAPP_EVENTTYPE_CHAR )
	//{
	//	volatile int dummy = 0;
	//	dummy = 32;
	//}

	bool uiCaptured = false;
	if (s_context.camera.m_thirdPerson == false)
	{
		uiCaptured = HandleEvent( e );
	}

	// The camera must always see button releases and focus loss, even when the UI
	// captures the event. Otherwise a release over an ImGui panel never clears the
	// drag flag and the camera keeps orbiting.
	const bool releaseOrUnfocus = e->type == SAPP_EVENTTYPE_MOUSE_UP || e->type == SAPP_EVENTTYPE_UNFOCUSED;
	if ( uiCaptured == false || releaseOrUnfocus )
	{
		s_context.camera.OnEvent( e );
	}

	// Releases go to the key table even when the UI captures them. Otherwise Ctrl let go
	// while the Ctrl+O picker is open stays down in the next sample.
	if ( e->type == SAPP_EVENTTYPE_KEY_UP )
	{
		SetKeyDown( e->key_code, false );
	}
	else if ( e->type == SAPP_EVENTTYPE_UNFOCUSED )
	{
		ClearKeysDown();
	}

	if ( uiCaptured )
	{
		return;
	}

	// Keep keyboard mods only. sokol packs the held mouse button into modifiers
	// (SAPP_MODIFIER_LMB == 0x100), which would defeat the sample's modifiers == 0 checks.
	const int mods = e->modifiers & ( SAPP_MODIFIER_SHIFT | SAPP_MODIFIER_CTRL | SAPP_MODIFIER_ALT | SAPP_MODIFIER_SUPER );

	switch ( e->type )
	{
		case SAPP_EVENTTYPE_KEY_DOWN:
			SetKeyDown( e->key_code, true );

			// Global shortcuts on first press; repeats are ignored. The sokol
			// analog of Box2D's KeyCallback.
			if ( e->key_repeat == false )
			{
				switch ( e->key_code )
				{
					case SAPP_KEYCODE_TAB:
						if ( mods & SAPP_MODIFIER_SHIFT )
						{
							bool hide = s_context.showUI || s_context.showText;
							s_context.showUI = !hide;
							s_context.showText = !hide;
						}
						else
						{
							// Plain Tab also restores text so it always leads back to the full view
							s_context.showUI = !s_context.showUI;
							s_context.showText = true;
						}
						break;

					case SAPP_KEYCODE_ESCAPE:
						// Layered cancel. An open picker is an ImGui popup that
						// already swallowed this. So peel the controls window, then
						// the selection. Quit lives on Ctrl+Q now.
						if ( s_context.showControls )
						{
							s_context.showControls = false;
						}
						else
						{
							// The replay viewer redraws the highlight from its own selection every
							// frame, so it has to clear that too
							ClearSelection();
							s_context.sample->Keyboard( e->key_code, ACTION_PRESS, mods );
						}
						break;

					case KEY_Q:
						if ( mods & SAPP_MODIFIER_CTRL )
						{
							sapp_request_quit();
							break;
						}
						s_context.sample->Keyboard( e->key_code, ACTION_PRESS, mods );
						break;

					case KEY_O:
						if ( mods & SAPP_MODIFIER_CTRL )
						{
							// Ctrl+O opens the fuzzy picker. Force the UI visible so it shows.
							s_context.showUI = true;
							s_context.openSamplePicker = true;
							break;
						}
						s_context.sample->Keyboard( e->key_code, ACTION_PRESS, mods );
						break;

					// Step forward. Backward is , and only a sample that can rewind
					// handles it, so that key falls through to the sample.
					case KEY_PERIOD:
						s_context.singleStep += ( mods & SAPP_MODIFIER_SHIFT ) ? 5 : 1;
						break;

					case SAPP_KEYCODE_P:
					case SAPP_KEYCODE_PAUSE:
						s_context.pause = !s_context.pause;
						break;

					case SAPP_KEYCODE_M:
						s_context.showMetrics = !s_context.showMetrics;
						break;

					case SAPP_KEYCODE_I:
						s_context.showProfile = !s_context.showProfile;
						break;

					case SAPP_KEYCODE_R:
						SelectSample( &s_context, s_context.sampleIndex, true );
						break;

					case SAPP_KEYCODE_LEFT_BRACKET:
						SelectSample( &s_context, ( s_context.sampleIndex + g_sampleCount - 1 ) % g_sampleCount, false );
						break;

					case SAPP_KEYCODE_RIGHT_BRACKET:
						SelectSample( &s_context, ( s_context.sampleIndex + 1 ) % g_sampleCount, false );
						break;

					case SAPP_KEYCODE_F:
						FrameSelection( &s_context );
						break;

					case SAPP_KEYCODE_HOME:
						s_context.sample->FocusHome();
						break;

					default:
						s_context.sample->Keyboard( e->key_code, ACTION_PRESS, mods );
						break;
				}
			}
			break;

		case SAPP_EVENTTYPE_CHAR:
			// ? toggles the controls window. Read the typed character so it works
			// on any layout and a text field can still type a literal ?, since the
			// picker captures the event before it reaches here.
			if ( e->char_code == '?' && e->key_repeat == false )
			{
				s_context.showControls = !s_context.showControls;
			}
			break;

		case SAPP_EVENTTYPE_MOUSE_DOWN:
			s_context.mouseX = e->mouse_x;
			s_context.mouseY = e->mouse_y;
			s_context.sample->MouseDown( { e->mouse_x, e->mouse_y }, e->mouse_button, mods );
			break;

		case SAPP_EVENTTYPE_MOUSE_UP:
			s_context.sample->MouseUp( { e->mouse_x, e->mouse_y }, e->mouse_button );
			break;

		case SAPP_EVENTTYPE_MOUSE_MOVE:
			s_context.mouseX = e->mouse_x;
			s_context.mouseY = e->mouse_y;
			s_context.mouseDX = e->mouse_dx;
			s_context.mouseDY = e->mouse_dy;
			s_context.sample->MouseMove( { e->mouse_x, e->mouse_y } );
			break;

		case SAPP_EVENTTYPE_RESIZED:
		{
			int w = sapp_width();
			int h = sapp_height();
			s_context.minimized = ( w == 0 || h == 0 );
			if ( s_context.minimized == false )
			{
				s_context.windowWidth = w;
				s_context.windowHeight = h;
			}
		}
		break;

		default:
			break;
	}
}

// This limits the render rate to the simulation rate. Physics debugging
// ergonomics require render frames and simulation frames to be one to one.
// I don't recommend this setup for games, where a decoupled render
// and simulation rate is desirable.
static void LimitFrameRate( uint64_t frameStart )
{
	// By limiting to the simulation hertz, this allows me to run the simulation
	// at 240Hz and render at that rate when using a 240Hz monitor. It also allows
	// me to run a 10Hz simulation in at the wall clock rate.
	float hertz = r3ClampFloat(s_context.hertz, 5.0f, 1000.0f);
	const float targetMs = 1000.0f / hertz;
	const float spinMs = 2.0f;

	int sleepMs = (int)( targetMs - spinMs - r3GetMilliseconds( frameStart ) );
	if ( sleepMs > 0 )
	{
		r3Sleep( sleepMs );
	}

	while ( r3GetMilliseconds( frameStart ) < targetMs )
	{
		r3Yield();
	}
}

static void OnFrame( void )
{
	if ( s_frameLimit >= 0 && s_frame >= s_frameLimit )
	{
		sapp_quit();
		return;
	}

	const uint64_t frameStart = r3GetTicks();

	// Nothing to draw while minimized. sapp reports a 0x0 framebuffer then, which
	// would drive the swapchain and every render target to zero size. Pace the
	// loop so it doesn't spin and bail.
	if ( s_context.minimized )
	{
		if ( s_frameLimit < 0 )
		{
			LimitFrameRate( frameStart );
		}
		return;
	}

	// Handle a deferred Replay > Open request before any GPU work this frame.
	// The native picker blocks on a nested run loop. Running it here (no pass
	// open, no buffers updated, no ImGui frame begun) keeps it from re-entering
	// a half-built frame the way it did when invoked from inside the UI callback.
	if ( s_context.openReplayPicker )
	{
		s_context.openReplayPicker = false;
		OpenReplayFileDialog( &s_context );
	}

	const float dt = (float)sapp_frame_duration();
	const int W = sapp_width();
	const int H = sapp_height();

	Camera& camera = s_context.camera;
	camera.Update( dt, W, H );

	// Push the current length scale and Z-up choice. The replay player sets length
	// units from its header on load and restores them on close, so querying every
	// frame tracks load/unload without extra wiring. Live samples sit at 1 unit per
	// meter, leaving the transform identity.
	camera.SetRenderTransform( r3GetLengthUnitsPerMeter(), s_context.viewZUp );
	camera.SetDrawDistance( s_context.drawDistance );

	// Sync the draw origin to the camera eye once per frame, before any drawing. This must hold even
	// for samples that drive their own Step without calling Sample::Step. Render re-syncs after Step
	// because a third person follow moves the eye while stepping. The draw origin is in simulation
	// space; the view folds in the scale and up axis.
	SetDrawOrigin( camera.DrawOrigin() );

	ResetFrameArena();

	// Apply the per-frame draw state the UI owns, then advance the sample. Step
	// queues the HUD text; Render fills the instance and overlay arenas via the
	// r3DebugDraw adapter and the sample's own Draw* calls.
	SetTransparentDynamic( s_context.transparentDynamic );
	SetTransparentKinematic( s_context.transparentKinematic );
	s_context.sample->ResetText();

	s_context.sample->Step();
	s_context.sample->Render();

	// Before RenderFrame so world labels drop too
	if ( s_context.showText == false )
	{
		ResetTextArena();
	}

	FrameInput fi{};
	fi.view = camera.View();
	fi.viewInv = camera.ViewInverse();
	fi.proj = camera.Proj();
	fi.projInv = camera.ProjInverse();
	fi.cameraPosition = camera.Position();
	// Read back the origin Render actually shifted to. A follow-cam sample can
	// move it during Step/Render, so reuse the live value rather than the eye.
	r3Pos drawOrigin = GetDrawOrigin();
	fi.drawOrigin = r3ToVec3( drawOrigin );
	// Wrap the origin to the grid period in double, before it narrows to float.
	// A float can't resolve a 1 m cell at 1e7 m, so feeding the raw origin to
	// the grid would shatter the lines. The pattern repeats every 10 cells, so
	// the wrapped offset draws identical lines at any distance.
	double gridPeriod = 10.0 * RBOX3D_GROUND_GRID_CELL_SIZE;
	fi.gridWrap.x = (float)fmod( (double)drawOrigin.x, gridPeriod );
	fi.gridWrap.y = (float)fmod( (double)drawOrigin.z, gridPeriod );
	fi.time = (float)sapp_frame_count() / 60.0f;
	fi.debugMode = s_context.debugView;
	fi.disableShadows = !s_context.enableShadows;
	fi.disableAmbientOcclusion = !s_context.enableGtao;
	fi.zUp = s_context.viewZUp;

	const sg_swapchain sc = sglue_swapchain();
	RenderFrame( &sc, &fi );

	// StartUIFrame runs after RenderFrame: it drains the text arena with the
	// camera state RenderFrame just latched and runs the UI draw callback.
	StartUIFrame( dt );

	RenderUI( &sc );
#if defined( SOKOL_GLCORE )
	if ( s_captureDir != nullptr && !CaptureFrame( W, H ) )
	{
		sg_commit();
		s_exitCode = 1;
		sapp_quit();
		return;
	}
#endif
	sg_commit();
	++s_frame;

	// For the Tracy profiler
	FrameMark;

	if ( s_frameLimit < 0 )
	{
		LimitFrameRate( frameStart );
	}
}

static void OnCleanup( void )
{
	// Destroy the sample first because it will destroy debug shapes.
	delete s_context.sample;
	s_context.sample = nullptr;
	s_context.Save();

	ShutdownUI();
	ShutdownRenderer();

	const int errors = GetRenderErrorCount();
	fprintf( stderr, "samples: %d frames, %d sokol errors\n", s_frame, errors );

#if defined( _WIN32 )
	timeEndPeriod( 1 );
#endif

	#ifdef TRACY_ENABLE
	tracy::ShutdownProfiler();
#endif

	// Return instead of exit so sokol frees its own window and context. main
	// dumps CRT leaks once sapp_run returns, past that teardown.
	if ( errors != 0 )
	{
		s_exitCode = 1;
	}
}

static void OnAppLog( const char* tag, uint32_t logLevel, uint32_t logItemId, const char* message, uint32_t lineNumber,
					  const char* filename, void* userData )
{
	(void)tag;
	(void)logItemId;
	(void)filename;
	(void)userData;
	(void)lineNumber;

	const char* level = ( logLevel == 0 ) ? "panic" : ( logLevel == 1 ) ? "error" : ( logLevel == 2 ) ? "warn" : "info";
	fprintf( stderr, "sokol(level %s) %s\n", level, message ? message : "(no message)" );

	if ( logLevel == 0 )
	{
		fprintf( stderr, "Ensure you have OpenGL 4.5 if on Linux" );
		exit( 1 );
	}
}

static sapp_desc BuildAppDesc( int argc, char** argv )
{
	for ( int i = 1; i < argc; ++i )
	{
		if ( strcmp( argv[i], "--frames" ) == 0 && i + 1 < argc )
		{
			s_frameLimit = atoi( argv[++i] );
		}
		else if ( strcmp( argv[i], "--sample" ) == 0 && i + 1 < argc )
		{
			s_sampleOverride = atoi( argv[++i] );
		}
		else if ( strcmp( argv[i], "--sample-name" ) == 0 )
		{
			if ( i + 1 == argc || argv[i + 1][0] == '\0' )
			{
				fprintf( stderr, "samples: --sample-name requires a sample name\n" );
				s_exitCode = 1;
				break;
			}
			s_sampleName = argv[++i];
		}
		else if ( strcmp( argv[i], "--replay" ) == 0 && i + 1 < argc )
		{
			const char* path = argv[++i];

			if ( g_replayIndex >= 0 )
			{
				snprintf( s_context.replayFile, sizeof( s_context.replayFile ), "%s", path );
				s_sampleOverride = g_replayIndex;
			}
		}
		else if ( strcmp( argv[i], "--zup" ) == 0 )
		{
			s_context.viewZUp = true;
		}
		else if ( strcmp( argv[i], "--relativity-off" ) == 0 )
		{
			s_context.relativityOff = true;
		}
		else if ( strcmp( argv[i], "--hide-ui" ) == 0 )
		{
			s_context.showUI = false;
			s_context.showText = true;
		}
		else if ( strcmp( argv[i], "--capture-dir" ) == 0 )
		{
			if ( i + 1 == argc || argv[i + 1][0] == '\0' )
			{
				fprintf( stderr, "samples: --capture-dir requires an output directory\n" );
				s_exitCode = 1;
				break;
			}
			s_captureDir = argv[++i];
		}
		else if ( strcmp( argv[i], "--width" ) == 0 && i + 1 < argc )
		{
			s_windowWidth = atoi( argv[++i] );
		}
		else if ( strcmp( argv[i], "--height" ) == 0 && i + 1 < argc )
		{
			s_windowHeight = atoi( argv[++i] );
		}
		else if ( strcmp( argv[i], "--hertz" ) == 0 && i + 1 < argc )
		{
			s_context.hertz = (float)atof( argv[++i] );
		}
	}

	sapp_desc desc{};
	desc.init_cb = OnInit;
	desc.frame_cb = OnFrame;
	desc.event_cb = OnEvent;
	desc.cleanup_cb = OnCleanup;
	desc.logger.func = OnAppLog;

	// GL 4.5 for glClipControl (reverse-Z). Ignored on D3D11 / Metal.
	desc.gl.major_version = 4;
	desc.gl.minor_version = 5;

	desc.width = s_windowWidth;
	desc.height = s_windowHeight;

	// No swap-chain MSAA. The renderer runs MSAA in its own scene target.
	desc.sample_count = 1;

	// Static so the pointer outlives sokol_main; sokol keeps it for the window lifetime.
	r3Version version = r3GetVersion();
	static char title[64];
	snprintf( title, sizeof( title ), "ReBox3d %d.%d.%d - %s precision", version.major, version.minor,
			  version.revision, r3IsDoublePrecision() ? "double" : "single" );
	desc.window_title = title;

	// Vsync off: the software limiter in OnFrame owns the cadence. A hard 60 Hz
	// cap under vsync would beat against a non-60 display and pace to the wrong rate.
	desc.swap_interval = 0;
	desc.high_dpi = true;

	return desc;
}

// The leak dump runs at CRT exit, after static destructors. Libraries such as ImGuizmo keep
// heap backed containers at file scope, and a dump right after sapp_run reports them.
int main( int argc, char** argv )
{
#if defined( _MSC_VER )
	_CrtSetReportMode( _CRT_WARN, _CRTDBG_MODE_DEBUG | _CRTDBG_MODE_FILE );
	_CrtSetReportFile( _CRT_WARN, _CRTDBG_FILE_STDOUT );
	_CrtSetDbgFlag( _CrtSetDbgFlag( _CRTDBG_REPORT_FLAG ) | _CRTDBG_LEAK_CHECK_DF );
#endif

	sapp_desc desc = BuildAppDesc( argc, argv );
	if ( s_exitCode != 0 )
	{
		return s_exitCode;
	}

#if !defined( SOKOL_GLCORE )
	if ( s_captureDir != nullptr )
	{
		fprintf( stderr, "samples: --capture-dir requires the OpenGL backend\n" );
		return 1;
	}
#endif

	SortSamples();
	if ( s_sampleName != nullptr )
	{
		s_sampleOverride = FindSampleByName( s_sampleName );
		if ( s_sampleOverride < 0 )
		{
			fprintf( stderr, "samples: no sample matches --sample-name '%s'\n", s_sampleName );
			return 1;
		}
	}

	sapp_run( &desc );

	return s_exitCode;
}
