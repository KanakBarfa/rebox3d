// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "imgui.h"
#include "implot.h"
#include "rendezvous.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

#include <math.h>
#include <stdio.h>
#include <vector>

class RelativityRendezvous : public Sample
{
public:
	explicit RelativityRendezvous( SampleContext* context )
		: Sample( context )
	{
		m_params = RendezvousDefaultParams();
		if ( m_context->relativityOff )
		{
			m_params.specialRelativity = false;
		}
		m_showWavefronts = true;
		m_showTelemetry = true;
		m_hasData = false;
		m_data = {};

		m_shadowSplitNear = 1.0f;
		m_shadowSplitFar = 140.0f;

		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 22.0f, 72.0f, { 42.0f, 2.0f, 0.0f } );
		}

		BuildScene();
	}

	~RelativityRendezvous() override
	{
		if ( m_hasData )
		{
			DestroyRendezvous( &m_data );
			m_hasData = false;
		}
	}

	void BuildScene()
	{
		if ( m_hasData )
		{
			DestroyRendezvous( &m_data );
			m_hasData = false;
		}

		AddGroundBox( 120.0f );
		m_data = CreateRendezvous( m_worldId, &m_params );
		m_hasData = true;
	}

	void Rebuild()
	{
		if ( m_hasData )
		{
			DestroyRendezvous( &m_data );
			m_hasData = false;
		}

		r3Capacity capacity = {};
		CreateWorld( &capacity );
		ResetProfile();
		BuildScene();
	}

	bool DrawControls() override
	{
		bool changed = false;

		if ( ImGui::Checkbox( "Special Relativity##Rel", &m_params.specialRelativity ) )
		{
			changed = true;
		}
		ImGui::SameLine();
		ImGui::TextDisabled( m_params.specialRelativity ? "contract + clocks" : "classical" );

		float beta = (float)m_params.cruiseBeta;
		if ( ImGui::SliderFloat( "Cruise Beta##Rel", &beta, 0.2f, 0.95f, "%.2f c" ) )
		{
			m_params.cruiseBeta = (double)beta;
			changed = true;
		}

		float c = (float)m_params.speedOfLight;
		if ( ImGui::SliderFloat( "c (m/s)##Rel", &c, 10.0f, 100.0f, "%.1f" ) )
		{
			m_params.speedOfLight = (double)c;
			changed = true;
		}

		float cadence = (float)m_params.pulseProperInterval;
		if ( ImGui::SliderFloat( "Pulse dTau##Rel", &cadence, 0.05f, 1.0f, "%.2f s" ) )
		{
			m_params.pulseProperInterval = (double)cadence;
			changed = true;
		}

		float hold = (float)m_params.apogeeHoldDuration;
		if ( ImGui::SliderFloat( "Apogee Hold##Rel", &hold, 0.0f, 2.0f, "%.2f s" ) )
		{
			m_params.apogeeHoldDuration = (double)hold;
			changed = true;
		}

		if ( ImGui::Checkbox( "Auto Station Pulses##Rel", &m_params.emitStationPulses ) )
		{
			m_data.schedule.params.emitStationPulses = m_params.emitStationPulses;
		}

		if ( ImGui::Checkbox( "Auto Traveler Pulses##Rel", &m_params.emitTravelerPulses ) )
		{
			m_data.schedule.params.emitTravelerPulses = m_params.emitTravelerPulses;
		}

		if ( ImGui::Checkbox( "Target Transform Mode##Rel", &m_params.useTargetTransform ) )
		{
			changed = true;
		}

		ImGui::Checkbox( "Show Wavefronts##Rel", &m_showWavefronts );
		ImGui::Checkbox( "Show Telemetry##Rel", &m_showTelemetry );

		if ( ImGui::Button( "Send Station Pulse##Rel" ) )
		{
			EmitManualRendezvousPulse( &m_data, Rendezvous_StationToTraveler );
		}

		if ( ImGui::Button( "Send Traveler Pulse##Rel" ) )
		{
			EmitManualRendezvousPulse( &m_data, Rendezvous_TravelerToStation );
		}

		if ( changed )
		{
			Rebuild();
		}

		return true;
	}

	void Step() override
	{
		bool willStep =
			( m_context->pause == false || m_context->singleStep > 0 ) && m_context->hertz > 0.0f;
		float timeStep = willStep ? 1.0f / m_context->hertz : 0.0f;

		if ( willStep )
		{
			PrepareRendezvousStep( &m_data, timeStep );
		}

		Sample::Step();

		if ( m_didStep )
		{
			RecordRendezvousStep( &m_data, timeStep );
		}

		DrawTelemetryLines();
	}

	void Render() override
	{
		r3Pos stationPos = r3Body_GetPosition( m_data.stationId );
		r3Pos travelerPos = r3Body_GetPosition( m_data.travelerId );
		r3Pos apogeePos = r3OffsetPos(
			stationPos, r3MulSV( (float)m_data.schedule.maxDistance, m_data.schedule.unitAxis ) );

		// Draw baseline path and milestone markers.
		DrawLine( stationPos, apogeePos, MakeColor( r3_colorDimGray ) );
		DrawPoint( stationPos, 7.0f, MakeColor( r3_colorGreen ) );
		DrawPoint( apogeePos, 7.0f, MakeColor( r3_colorOrange ) );

		// Rest-length outline for comparison with the contracted shape.
		r3WorldTransform travelerTransform = r3Body_GetTransform( m_data.travelerId );
		r3AffineTransform restTransform = r3MakeAffineTransform(
			r3MakeMatrixFromQuat( travelerTransform.q ), travelerTransform.p );
		DrawContractedBox( restTransform, { 0.9f, 0.55f, 0.55f }, MakeColor( r3_colorDimGray ) );

		// Draw Lorentz-contracted rest-box outline of the traveler.
		DrawContractedBox( r3Body_GetAffineTransform( m_data.travelerId ), { 0.9f, 0.55f, 0.55f },
						   MakeColor( r3_colorCyan ) );

		// World-space clock labels above station and traveler.
		DrawString3D( r3OffsetPos( stationPos, { 0.0f, 1.8f, 0.0f } ), MakeColor( r3_colorWhite ),
					  "Station tau = %.3f s", RendezvousClock( &m_data, m_data.stationId ) );
		DrawString3D( r3OffsetPos( travelerPos, { 0.0f, 1.5f, 0.0f } ), MakeColor( r3_colorCyan ),
					  "Traveler tau = %.3f s (gamma=%.2f)",
					  RendezvousClock( &m_data, m_data.travelerId ),
					  r3Body_GetGamma( m_data.travelerId ) );

		if ( m_showWavefronts )
		{
			DrawRadioEvents();
		}
	}

	void DrawSampleWindows() override
	{
		if ( m_showTelemetry == false )
		{
			return;
		}

		float fontSize = ImGui::GetFontSize();
		float leftMargin =
			IsProfileVisible() ? ( GetProfilePanelWidth() + fontSize ) : ( 0.5f * fontSize );
		float rightPanel = InfoPanelWidthEm() * fontSize + fontSize;
		float availW = r3MaxFloat( 320.0f, (float)m_camera->m_width - leftMargin - rightPanel );
		float winW = r3MinFloat( 640.0f, availW );
		float winH = 260.0f;

		ImGui::SetNextWindowPos(
			ImVec2( leftMargin, (float)m_camera->m_height - winH - 0.5f * fontSize ),
			ImGuiCond_FirstUseEver );
		ImGui::SetNextWindowSize( ImVec2( winW, winH ), ImGuiCond_FirstUseEver );

		if ( ImGui::Begin( "Rendezvous Telemetry", &m_showTelemetry ) )
		{
			if ( ImGui::BeginTabBar( "RendezvousTabs" ) )
			{
				if ( ImGui::BeginTabItem( "Send / Receive Events" ) )
				{
					DrawEventTable();
					ImGui::EndTabItem();
				}

				if ( ImGui::BeginTabItem( "Spacetime Diagram" ) )
				{
					DrawSpacetimePlot();
					ImGui::EndTabItem();
				}

				ImGui::EndTabBar();
			}
		}
		ImGui::End();
	}

	static Sample* Create( SampleContext* context )
	{
		return new RelativityRendezvous( context );
	}

private:
	static void DrawContractedBox( r3AffineTransform affine, r3Vec3 extents, Vec4 color )
	{
		float signs[2] = { -1.0f, 1.0f };
		r3Pos corners[8];
		for ( int xi = 0; xi < 2; ++xi )
		{
			for ( int yi = 0; yi < 2; ++yi )
			{
				for ( int zi = 0; zi < 2; ++zi )
				{
					r3Vec3 local = { signs[xi] * extents.x, signs[yi] * extents.y,
									 signs[zi] * extents.z };
					corners[( xi << 2 ) | ( yi << 1 ) | zi] =
						r3TransformAffinePoint( affine, local );
				}
			}
		}

		const int edges[12][2] = {
			{ 0, 4 }, { 4, 5 }, { 5, 1 }, { 1, 0 }, { 2, 6 }, { 6, 7 },
			{ 7, 3 }, { 3, 2 }, { 0, 2 }, { 4, 6 }, { 5, 7 }, { 1, 3 },
		};
		for ( int i = 0; i < 12; ++i )
		{
			DrawLine( corners[edges[i][0]], corners[edges[i][1]], color );
		}
	}

	void DrawRadioEvents()
	{
		double c = m_data.schedule.params.speedOfLight;
		double now = m_data.labTime;

		for ( int i = 0; i < m_data.pulseCount; ++i )
		{
			const RendezvousPulse& p = m_data.pulses[i];
			bool isS2T = p.direction == Rendezvous_StationToTraveler;
			Vec4 color = isS2T ? MakeColor( r3_colorGold ) : MakeColor( r3_colorAqua );

			bool inFlight = !p.received || now <= p.receiveLabTime;
			if ( inFlight && now >= p.emitLabTime )
			{
				float radius = (float)( c * ( now - p.emitLabTime ) );
				if ( radius > 0.05f )
				{
					r3Sphere wave = { .center = r3Vec3_zero, .radius = radius };
					DrawWireSphere( { p.emitPosition, r3Quat_identity }, &wave, 24, color );
				}
				DrawPoint( p.emitPosition, 6.0f, color );
			}
			else if ( p.received && ( now - p.receiveLabTime ) < 0.35 )
			{
				DrawLine( p.emitPosition, p.receivePosition, color );
				DrawPoint( p.emitPosition, 5.0f, color );
				DrawPoint( p.receivePosition, 8.0f, MakeColor( r3_colorLime ) );
			}
		}
	}

	void FindLatestPulsePair( RendezvousDirection dir, const RendezvousPulse** outLatest,
							  const RendezvousPulse** outPrev ) const
	{
		*outLatest = nullptr;
		*outPrev = nullptr;
		for ( int i = m_data.pulseCount - 1; i >= 0; --i )
		{
			const RendezvousPulse* p = &m_data.pulses[i];
			if ( p->direction != dir || !p->received )
			{
				continue;
			}
			if ( *outLatest == nullptr )
			{
				*outLatest = p;
			}
			else
			{
				*outPrev = p;
				break;
			}
		}
	}

	void DrawTelemetryLines()
	{
		RendezvousAnalyticState analytic =
			RendezvousEvalAnalytic( &m_data.schedule, m_data.labTime );
		double stationTau = RendezvousClock( &m_data, m_data.stationId );
		double travelerTau = RendezvousClock( &m_data, m_data.travelerId );
		double speed = r3Body_GetSpeed( m_data.travelerId );
		double gamma = r3Body_GetGamma( m_data.travelerId );
		double clockDiff = stationTau - travelerTau;

		DrawTextLine( "Mode: %s | Lab time t = %.3f s | %s | c = %.1f m/s",
					  m_params.specialRelativity ? "special relativity" : "classical",
					  m_data.labTime, RendezvousPhaseName( analytic.phase ),
					  m_data.schedule.params.speedOfLight );
		DrawTextLine( "Station tau = %.4f s | Traveler tau = %.4f s | gap = %.4f s", stationTau,
					  travelerTau, clockDiff );
		DrawTextLine( "Analytic tau = %.4f s (err %.2e s) | x = %.2f m | v = %.2f m/s (gamma=%.3f)",
					  analytic.properTime, fabs( travelerTau - analytic.properTime ),
					  analytic.distance, speed, gamma );

		const RendezvousPulse* latestS2T = nullptr;
		const RendezvousPulse* prevS2T = nullptr;
		FindLatestPulsePair( Rendezvous_StationToTraveler, &latestS2T, &prevS2T );
		if ( latestS2T != nullptr )
		{
			double doppler = ( prevS2T != nullptr &&
							   ( latestS2T->emitProperTime - prevS2T->emitProperTime ) > 1e-9 )
								 ? ( latestS2T->receiveProperTime - prevS2T->receiveProperTime ) /
									   ( latestS2T->emitProperTime - prevS2T->emitProperTime )
								 : 0.0;
			DrawTextLine( "S->T #%d: send (t=%.3f, tau=%.3f) -> recv (t=%.3f, tau=%.3f) dt=%.3f s "
						  "doppler=%.3f",
						  latestS2T->sequence, latestS2T->emitLabTime, latestS2T->emitProperTime,
						  latestS2T->receiveLabTime, latestS2T->receiveProperTime,
						  latestS2T->lightTravelTime, doppler );
		}

		const RendezvousPulse* latestT2S = nullptr;
		const RendezvousPulse* prevT2S = nullptr;
		FindLatestPulsePair( Rendezvous_TravelerToStation, &latestT2S, &prevT2S );
		if ( latestT2S != nullptr )
		{
			double doppler = ( prevT2S != nullptr &&
							   ( latestT2S->emitProperTime - prevT2S->emitProperTime ) > 1e-9 )
								 ? ( latestT2S->receiveProperTime - prevT2S->receiveProperTime ) /
									   ( latestT2S->emitProperTime - prevT2S->emitProperTime )
								 : 0.0;
			DrawTextLine( "T->S #%d: send (t=%.3f, tau=%.3f) -> recv (t=%.3f, tau=%.3f) dt=%.3f s "
						  "doppler=%.3f",
						  latestT2S->sequence, latestT2S->emitLabTime, latestT2S->emitProperTime,
						  latestT2S->receiveLabTime, latestT2S->receiveProperTime,
						  latestT2S->lightTravelTime, doppler );
		}
	}

	void DrawEventTable()
	{
		const ImGuiTableFlags flags = ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg |
									  ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
		if ( ImGui::BeginTable( "PulseEvents", 7, flags ) )
		{
			ImGui::TableSetupScrollFreeze( 0, 1 );
			ImGui::TableSetupColumn( "Dir" );
			ImGui::TableSetupColumn( "#" );
			ImGui::TableSetupColumn( "Emit (t, tau)" );
			ImGui::TableSetupColumn( "Recv (t, tau)" );
			ImGui::TableSetupColumn( "Light dt" );
			ImGui::TableSetupColumn( "Analytic dt" );
			ImGui::TableSetupColumn( "Doppler" );
			ImGui::TableHeadersRow();

			const RendezvousPulse* prevByDir[2] = { nullptr, nullptr };
			std::vector<double> dopplers( (size_t)m_data.pulseCount, 0.0 );
			for ( int i = 0; i < m_data.pulseCount; ++i )
			{
				const RendezvousPulse* p = &m_data.pulses[i];
				int d = (int)p->direction;
				if ( p->received && prevByDir[d] != nullptr )
				{
					double dEmit = p->emitProperTime - prevByDir[d]->emitProperTime;
					if ( dEmit > 1e-9 )
					{
						dopplers[(size_t)i] =
							( p->receiveProperTime - prevByDir[d]->receiveProperTime ) / dEmit;
					}
				}
				if ( p->received )
				{
					prevByDir[d] = p;
				}
			}

			for ( int i = m_data.pulseCount - 1; i >= 0; --i )
			{
				const RendezvousPulse& p = m_data.pulses[i];
				ImGui::TableNextRow();
				ImGui::TableSetColumnIndex( 0 );
				ImGui::Text( "%s%s", p.direction == Rendezvous_StationToTraveler ? "S->T" : "T->S",
							 p.isManual ? "*" : "" );
				ImGui::TableSetColumnIndex( 1 );
				ImGui::Text( "%d", p.sequence );
				ImGui::TableSetColumnIndex( 2 );
				ImGui::Text( "%.3f, %.3f", p.emitLabTime, p.emitProperTime );
				ImGui::TableSetColumnIndex( 3 );
				if ( p.received )
				{
					ImGui::Text( "%.3f, %.3f", p.receiveLabTime, p.receiveProperTime );
				}
				else
				{
					ImGui::TextUnformatted( "in flight" );
				}
				ImGui::TableSetColumnIndex( 4 );
				if ( p.received )
				{
					ImGui::Text( "%.4f", p.lightTravelTime );
				}
				else
				{
					ImGui::TextUnformatted( "-" );
				}
				ImGui::TableSetColumnIndex( 5 );
				ImGui::Text( "%.4f", p.analyticLightTravelTime );
				ImGui::TableSetColumnIndex( 6 );
				if ( dopplers[(size_t)i] > 0.0 )
				{
					ImGui::Text( "%.3f", dopplers[(size_t)i] );
				}
				else
				{
					ImGui::TextUnformatted( "-" );
				}
			}

			ImGui::EndTable();
		}
	}

	void DrawSpacetimePlot()
	{
		int count = m_data.travelerCount;
		if ( count < 2 )
		{
			return;
		}

		std::vector<double> tVals( (size_t)count );
		std::vector<double> xStation( (size_t)count );
		std::vector<double> xTraveler( (size_t)count );
		r3Pos base = m_data.schedule.params.stationPosition;
		r3Vec3 axis = m_data.schedule.unitAxis;

		for ( int i = 0; i < count; ++i )
		{
			tVals[(size_t)i] = m_data.travelerWorldline[i].labTime;
			r3Vec3 ds = r3SubPos( m_data.stationWorldline[i].position, base );
			r3Vec3 dt = r3SubPos( m_data.travelerWorldline[i].position, base );
			xStation[(size_t)i] = r3Dot( ds, axis );
			xTraveler[(size_t)i] = r3Dot( dt, axis );
		}

		ImVec2 avail = ImGui::GetContentRegionAvail();
		if ( ImPlot::BeginPlot( "Spacetime (t vs x)", avail, ImPlotFlags_NoMenus ) )
		{
			ImPlot::SetupAxes( "Distance along axis (m)", "Lab time t (s)" );
			ImPlot::PlotLine( "Station", xStation.data(), tVals.data(), count );
			ImPlot::PlotLine( "Traveler", xTraveler.data(), tVals.data(), count );

			for ( int i = 0; i < m_data.pulseCount; ++i )
			{
				const RendezvousPulse& p = m_data.pulses[i];
				if ( !p.received )
				{
					continue;
				}
				double xs[2] = {
					(double)r3Dot( r3SubPos( p.emitPosition, base ), axis ),
					(double)r3Dot( r3SubPos( p.receivePosition, base ), axis ),
				};
				double ts[2] = { p.emitLabTime, p.receiveLabTime };
				ImVec4 col = p.direction == Rendezvous_StationToTraveler
								 ? ImVec4( 1.0f, 0.85f, 0.2f, 0.65f )
								 : ImVec4( 0.2f, 0.9f, 1.0f, 0.65f );
				ImPlot::SetNextLineStyle( col );
				ImPlot::PlotLine( "##ray", xs, ts, 2 );
			}

			ImPlot::EndPlot();
		}
	}

	RendezvousParams m_params;
	RendezvousData m_data;
	bool m_hasData;
	bool m_showWavefronts;
	bool m_showTelemetry;
};

static int sampleRelativityRendezvous =
	RegisterSample( "Relativity", "Clock & Radio Rendezvous", RelativityRendezvous::Create );
