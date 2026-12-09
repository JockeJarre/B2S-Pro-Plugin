// license:GPLv3+

// B2S Pro: Path Animation, a port of shared\PathAnimation.vb (settings, geometry, mover, magnet) and of
// the Path Animation runtime of B2SPictureBox / B2SData (B2S Pro Server 3.0.15).
// Coordinates are image-snippet CENTERS in backglass-image pixels. Nothing here runs unless a
// backglass image snippet of a B2S Pro file has PathAnim="1".

#pragma once

#include "common.h"
#include "B2SDataModel.h"
#include "pro/B2SProData.h"
#include "tinyxml2/tinyxml2.h"

#include <functional>
#include <map>
#include <memory>
#include <vector>

namespace B2S {

class B2SServer;
class B2SProMotionSystem;

// PathAnimTriggerType: 1 solenoid, 2 lamp, 3 B2S ID, 4 switch
struct ProPathTrigger
{
   int type = 0;
   int id = 0;
   bool IsSet() const { return type != 0 && id > 0; }
   static ProPathTrigger Parse(std::string_view text);
};

struct ProPathSwitch
{
   int switchId = 0;
   float position = 0.f;
};

// PathAnimDriveMode
enum class ProPathMode
{
   GoToStop = 0,
   StepStops = 1,
   RunStop = 2,
   PositionValue = 3,
   PopDrop = 4,
};

// PathAnimSettings (runtime part: the editor-only members are not needed)
struct ProPathSettings
{
   vector<ProPoint> points;
   bool closed = false;
   bool smooth = false;
   vector<float> stops;
   ProPathMode mode = ProPathMode::GoToStop;
   vector<ProPathTrigger> stopTriggers;
   ProPathTrigger forwardTrigger, runTrigger, valueTrigger, homeTrigger;
   float speed = 600.f;
   bool rotate = false;
   float rotateOffset = 0.f;
   vector<ProPathSwitch> switches;
   int carryId = 0;
   ProPathTrigger dropTrigger;
   bool returnAfterDrop = false;
   bool dropAtEnd = false;
   int bounce = 0;
   float returnSpeed = -1.f;

   void Normalize();
   ProPathTrigger StopTrigger(int index) const;
   // PathAnimSettings.ReadFrom: nullptr when the node has no Path Animation
   static std::unique_ptr<ProPathSettings> ReadFrom(const tinyxml2::XMLElement& node);
};

// PathAnimGeometry: the path as a dense polyline with arc-length lookup
class ProPathGeometry final
{
public:
   ProPathGeometry(const vector<ProPoint>& points, bool closed, bool smooth);
   bool Closed() const { return m_closed; }
   double Length() const { return m_length; }
   double NormalizeDistance(double distance) const;
   ProPoint PositionAt(double distance) const;
   float AngleAt(double distance, float scaleX = 1.f, float scaleY = 1.f) const;

private:
   vector<ProPoint> m_samples;
   vector<double> m_cumulative;
   bool m_closed = false;
   double m_length = 0.0;
   int SegmentAt(double distance) const;
};

// PathAnimMover: time driven motion state
class ProPathMover final
{
public:
   ProPathMover(const ProPathSettings& settings, const ProPathGeometry& geometry);

   void SetSnippetSize(float w, float h);
   int StopCount() const { return static_cast<int>(m_settings.stops.size()); }
   bool IsMoving() const;
   void GoToStop(int stopNumber);
   void StepBy(int delta);
   void Run();
   void Halt();
   void Home();
   bool Advance(double elapsedMs);
   ProPoint Position() const;
   float Angle(float scaleX = 1.f, float scaleY = 1.f) const;
   bool TakeEndReached();
   vector<int> TakeSwitchHits();
   float SnippetW() const { return m_snippetW; }
   float SnippetH() const { return m_snippetH; }

private:
   const ProPathSettings& m_settings;
   const ProPathGeometry& m_geometry;
   double m_current = 0.0;
   double m_target = 0.0;
   int m_targetStop = 0;
   bool m_running = false;
   double m_switchCheckedD = 0.0;
   double m_endCheckedD = 0.0;
   float m_snippetW = 0.f, m_snippetH = 0.f;
   double m_bounceMs = -1.0;
   double m_moveFrom = 0.0;
   double m_bounceAmount = 0.0;

   void Reset();
   double StopDistance(int index) const;
   double FrontOffset() const;
   double FrontDistance() const { return m_current + FrontOffset(); }
   double TargetFor(int index) const;
   float MoveSpeed() const;
   void BeginMove();
   void Landed();
   double BounceOffset() const;
};

// PathAnimMagnet: picks up another snippet by touch and carries it
class ProPathMagnet final
{
public:
   bool Carrying() const { return m_carrying; }
   bool Returning() const { return m_returning; }
   void StartReturn() { m_returning = true; }
   void ReturnFinished() { m_returning = false; }
   void Reset();
   bool Update(ProPoint carrierCenter, float carrierW, float carrierH, float carrierAngle, const ProRect& riderBounds);
   ProPoint RiderCenter(ProPoint carrierCenter, float carrierAngle) const;
   void Drop();
   static bool Touches(ProPoint carrierCenter, float carrierW, float carrierH, float carrierAngle, const ProRect& riderBounds);

private:
   bool m_carrying = false;
   bool m_mustSeparate = false;
   bool m_returning = false;
   ProPoint m_offsetLocal;
};

// Path Animation snippets of one backglass (B2SPictureBox path runtime + B2SData.PathAnimTriggerChanged)
class B2SProPathSystem final
{
public:
   B2SProPathSystem(B2STable& table, B2SProMotionSystem& motion);
   bool Empty() const { return m_items.empty(); }

   using Resolver = std::function<std::function<void()>(B2SRomIDType romIdType, int romId, float* target)>;
   void BindTriggers(const Resolver& resolver);
   // Polls the triggers and advances every path snippet (backglass window only)
   void Update(B2SServer* server, float elapsedS);

   // Physics ball hand-off of a carried rider (B2SData.HoldPhysicsBall / ReleasePhysicsBall)
   std::function<void(B2SBulb&)> holdPhysicsBall = [](B2SBulb&) { };
   std::function<void(B2SBulb&)> releasePhysicsBall = [](B2SBulb&) { };

private:
   struct Item
   {
      B2SBulb* bulb = nullptr;
      std::unique_ptr<ProPathSettings> settings;
      std::unique_ptr<ProPathGeometry> geometry;
      std::unique_ptr<ProPathMover> mover;
      ProPathMagnet magnet;
      B2SBulb* rider = nullptr;
      bool prepared = false;
      bool applyPending = false;
   };
   B2STable& m_table;
   B2SProMotionSystem& m_motion;
   vector<std::unique_ptr<Item>> m_items;
   B2SServer* m_server = nullptr;

   struct EdgeSource
   {
      float value = -1.f;
      std::function<void()> updater = []() { };
   };
   std::map<std::pair<int, int>, EdgeSource> m_edges; // ROM sources keyed by (path trigger type, id)
   std::map<int, uint64_t> m_b2sStamps;                // B2S IDs: last seen script stamp
   std::map<int, int> m_states;                       // pathAnimTriggerStates: key type * 100000 + id

   void TriggerChanged(int type, int id, int value);
   void HandleTrigger(Item& item, int type, int id, int value, int previous);
   void ApplyPosition(Item& item);
   void UpdateMagnet(Item& item);
   void DropRider(Item& item);
};

}
