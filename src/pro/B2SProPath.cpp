// license:GPLv3+

// B2S Pro: Path Animation, a port of shared\PathAnimation.vb and of the Path Animation runtime of
// B2SPictureBox / B2SData (B2S Pro Server 3.0.15). Line by line with the reference; the Server's
// WinForms timer is replaced by the frame time and its screen mapping by the authored coordinates
// the plugin draws in (the backglass scaling is applied by the renderer).

#include "B2SProPath.h"
#include "B2SProMotion.h"
#include "B2SServer.h"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace B2S {

static constexpr double kPi = 3.14159265358979323846;

// ---- parsing helpers (Integer/Single.TryParse with the invariant culture) ----

static vector<std::string_view> SplitView(std::string_view text, char delimiter)
{
   vector<std::string_view> parts;
   size_t start = 0;
   for (;;)
   {
      const size_t pos = text.find(delimiter, start);
      if (pos == std::string_view::npos)
      {
         parts.push_back(text.substr(start));
         return parts;
      }
      parts.push_back(text.substr(start, pos - start));
      start = pos + 1;
   }
}

static std::string_view AttrText(const tinyxml2::XMLElement& node, const char* name)
{
   const char* v = node.Attribute(name);
   return v ? std::string_view(v) : std::string_view();
}

static int ReadIntOr(const tinyxml2::XMLElement& node, const char* name, int fallback)
{
   int value = fallback;
   if (!ProParseInt(AttrText(node, name), value))
      return fallback;
   return value;
}

static float ReadFloatOr(const tinyxml2::XMLElement& node, const char* name, float fallback)
{
   float value = fallback;
   if (!ProParseFloat(AttrText(node, name), value))
      return fallback;
   return value;
}

static bool AttrIsOne(const tinyxml2::XMLElement& node, const char* name) { return AttrText(node, name) == "1"; }

static vector<float> EvenStops(int count, bool closed)
{
   vector<float> result;
   count = std::clamp(count, 1, 200);
   if (count == 1)
      result.push_back(0.f);
   else if (closed)
      for (int index = 0; index < count; index++)
         result.push_back(static_cast<float>(static_cast<double>(index) / count));
   else
      for (int index = 0; index < count; index++)
         result.push_back(static_cast<float>(static_cast<double>(index) / (count - 1)));
   return result;
}

ProPathTrigger ProPathTrigger::Parse(std::string_view text)
{
   ProPathTrigger result;
   while (!text.empty() && (text.front() == ' ' || text.front() == '\t' || text.front() == '\r' || text.front() == '\n'))
      text.remove_prefix(1);
   while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r' || text.back() == '\n'))
      text.remove_suffix(1);
   if (text.empty())
      return result;
   const vector<std::string_view> parts = SplitView(text, ':');
   if (parts.size() != 2)
      return result;
   int t = 0, id = 0;
   if (!ProParseInt(parts[0], t) || !ProParseInt(parts[1], id))
      return result;
   if (t < 1 || t > 4 || id < 1 || id > 999)
      return result;
   result.type = t;
   result.id = id;
   return result;
}

ProPathTrigger ProPathSettings::StopTrigger(int index) const
{
   if (index < 0 || index >= static_cast<int>(stopTriggers.size()))
      return {};
   return stopTriggers[index];
}

// PathAnimSettings.Normalize
void ProPathSettings::Normalize()
{
   vector<std::pair<float, ProPathTrigger>> pairs;
   for (int index = 0; index < static_cast<int>(stops.size()); index++)
   {
      float f = std::max(0.f, std::min(1.f, stops[index]));
      if (closed && f >= 1.f)
         f = 0.f;
      pairs.emplace_back(f, StopTrigger(index));
   }
   std::stable_sort(pairs.begin(), pairs.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
   stops.clear();
   stopTriggers.clear();
   for (const auto& pair : pairs)
   {
      if (stops.size() >= 200)
         break;
      if (!stops.empty() && std::abs(stops.back() - pair.first) < 0.0001f)
         continue;
      stops.push_back(pair.first);
      stopTriggers.push_back(pair.second);
   }
   speed = std::max(0.f, std::min(20000.f, speed));
   bounce = std::clamp(bounce, 0, 100);
   if (returnSpeed < 0.f)
      returnSpeed = -1.f;
   else
      returnSpeed = std::min(20000.f, returnSpeed);
   vector<ProPathSwitch> clean;
   for (const ProPathSwitch& sw : switches)
   {
      if (sw.switchId < 1 || sw.switchId > 255)
         continue;
      float f = std::max(0.f, std::min(1.f, sw.position));
      if (closed && f >= 1.f)
         f = 0.f;
      clean.push_back({ sw.switchId, f });
      if (clean.size() >= 32)
         break;
   }
   switches = std::move(clean);
}

// PathAnimSettings.ReadFrom
std::unique_ptr<ProPathSettings> ProPathSettings::ReadFrom(const tinyxml2::XMLElement& node)
{
   if (!AttrIsOne(node, "PathAnim"))
      return nullptr;
   auto s = std::make_unique<ProPathSettings>();
   s->points = ProParsePoints(AttrText(node, "PathAnimPoints"));
   if (s->points.size() < 2)
      return nullptr;
   s->closed = AttrIsOne(node, "PathAnimClosed");
   s->smooth = AttrIsOne(node, "PathAnimSmooth");
   for (const std::string_view part : SplitView(AttrText(node, "PathAnimStops"), ';'))
   {
      float f = 0.f;
      if (ProParseFloat(part, f))
         s->stops.push_back(f);
   }
   if (s->stops.empty())
      s->stops = EvenStops(2, s->closed);
   s->mode = static_cast<ProPathMode>(std::clamp(ReadIntOr(node, "PathAnimMode", 0), 0, 4));
   const vector<std::string_view> triggers = SplitView(AttrText(node, "PathAnimStopTriggers"), ';');
   for (size_t index = 0; index < s->stops.size(); index++)
      s->stopTriggers.push_back(index < triggers.size() ? ProPathTrigger::Parse(triggers[index]) : ProPathTrigger());
   s->forwardTrigger = ProPathTrigger::Parse(AttrText(node, "PathAnimForward"));
   s->runTrigger = ProPathTrigger::Parse(AttrText(node, "PathAnimRun"));
   s->valueTrigger = ProPathTrigger::Parse(AttrText(node, "PathAnimValue"));
   s->homeTrigger = ProPathTrigger::Parse(AttrText(node, "PathAnimHome"));
   s->speed = ReadFloatOr(node, "PathAnimSpeed", 600.f);
   s->rotate = AttrIsOne(node, "PathAnimRotate");
   s->rotateOffset = ReadFloatOr(node, "PathAnimRotateOffset", 0.f);
   for (const std::string_view part : SplitView(AttrText(node, "PathAnimSwitches"), ';'))
   {
      const vector<std::string_view> pieces = SplitView(part, '@');
      if (pieces.size() != 2)
         continue;
      int id = 0;
      float f = 0.f;
      if (ProParseInt(pieces[0], id) && ProParseFloat(pieces[1], f))
         s->switches.push_back({ id, f });
   }
   s->carryId = std::max(0, ReadIntOr(node, "PathAnimCarry", 0));
   s->dropTrigger = ProPathTrigger::Parse(AttrText(node, "PathAnimDrop"));
   s->returnAfterDrop = AttrIsOne(node, "PathAnimDropReturn");
   s->dropAtEnd = AttrIsOne(node, "PathAnimDropAtEnd");
   s->bounce = ReadIntOr(node, "PathAnimBounce", 0);
   s->returnSpeed = ReadFloatOr(node, "PathAnimReturnSpeed", -1.f);
   s->Normalize();
   return s;
}

// ---- PathAnimGeometry ----

static ProPoint PointAt(const vector<ProPoint>& points, int index, bool closed)
{
   const int n = static_cast<int>(points.size());
   if (closed)
      return points[((index % n) + n) % n];
   return points[std::max(0, std::min(n - 1, index))];
}

static ProPoint CatmullRom(ProPoint p0, ProPoint p1, ProPoint p2, ProPoint p3, float t)
{
   const float t2 = t * t;
   const float t3 = t2 * t;
   return { 0.5f * (2.f * p1.x + (-p0.x + p2.x) * t + (2.f * p0.x - 5.f * p1.x + 4.f * p2.x - p3.x) * t2 + (-p0.x + 3.f * p1.x - 3.f * p2.x + p3.x) * t3),
      0.5f * (2.f * p1.y + (-p0.y + p2.y) * t + (2.f * p0.y - 5.f * p1.y + 4.f * p2.y - p3.y) * t2 + (-p0.y + 3.f * p1.y - 3.f * p2.y + p3.y) * t3) };
}

ProPathGeometry::ProPathGeometry(const vector<ProPoint>& points, bool closed, bool smooth)
{
   constexpr int samplesPerSegment = 24;
   m_closed = closed && points.size() >= 3;
   if (points.empty())
      m_samples.push_back({});
   else if (points.size() == 1)
      m_samples.push_back(points[0]);
   else if (!smooth)
   {
      m_samples = points;
      if (m_closed)
         m_samples.push_back(points[0]);
   }
   else
   {
      const int n = static_cast<int>(points.size());
      const int segmentCount = m_closed ? n : n - 1;
      for (int segment = 0; segment < segmentCount; segment++)
      {
         const ProPoint p0 = PointAt(points, segment - 1, m_closed);
         const ProPoint p1 = PointAt(points, segment, m_closed);
         const ProPoint p2 = PointAt(points, segment + 1, m_closed);
         const ProPoint p3 = PointAt(points, segment + 2, m_closed);
         for (int stepIndex = 0; stepIndex < samplesPerSegment; stepIndex++)
            m_samples.push_back(CatmullRom(p0, p1, p2, p3, static_cast<float>(static_cast<double>(stepIndex) / samplesPerSegment)));
      }
      m_samples.push_back(m_closed ? points[0] : points[n - 1]);
   }
   double total = 0.0;
   m_cumulative.push_back(0.0);
   for (size_t index = 1; index < m_samples.size(); index++)
   {
      // VB: Single - Single is computed in Single, then widened to Double
      const double dx = static_cast<float>(m_samples[index].x - m_samples[index - 1].x);
      const double dy = static_cast<float>(m_samples[index].y - m_samples[index - 1].y);
      total += std::sqrt(dx * dx + dy * dy);
      m_cumulative.push_back(total);
   }
   m_length = total;
}

double ProPathGeometry::NormalizeDistance(double distance) const
{
   if (m_length <= 0.0)
      return 0.0;
   if (m_closed)
   {
      double d = std::fmod(distance, m_length);
      if (d < 0.0)
         d += m_length;
      return d;
   }
   return std::max(0.0, std::min(m_length, distance));
}

int ProPathGeometry::SegmentAt(double distance) const
{
   int lo = 0;
   int hi = static_cast<int>(m_cumulative.size()) - 1;
   while (hi - lo > 1)
   {
      const int mid = (lo + hi) / 2;
      if (m_cumulative[mid] <= distance)
         lo = mid;
      else
         hi = mid;
   }
   return lo;
}

ProPoint ProPathGeometry::PositionAt(double distance) const
{
   if (m_samples.size() == 1 || m_length <= 0.0)
      return m_samples[0];
   const double d = NormalizeDistance(distance);
   const int i = SegmentAt(d);
   if (i >= static_cast<int>(m_samples.size()) - 1)
      return m_samples.back();
   const double segLength = m_cumulative[i + 1] - m_cumulative[i];
   const float t = segLength <= 0.0 ? 0.f : static_cast<float>((d - m_cumulative[i]) / segLength);
   return { m_samples[i].x + (m_samples[i + 1].x - m_samples[i].x) * t, m_samples[i].y + (m_samples[i + 1].y - m_samples[i].y) * t };
}

float ProPathGeometry::AngleAt(double distance, float scaleX, float scaleY) const
{
   if (m_samples.size() < 2 || m_length <= 0.0)
      return 0.f;
   const double d = NormalizeDistance(distance);
   const double span = std::max(1.0, m_length * 0.004);
   ProPoint a, b;
   if (m_closed)
   {
      a = PositionAt(d - span);
      b = PositionAt(d + span);
   }
   else
   {
      a = PositionAt(std::max(0.0, d - span));
      b = PositionAt(std::min(m_length, d + span));
   }
   // VB: (Single - Single) * Single is computed in Single, then widened to Double
   const double dx = static_cast<float>((b.x - a.x) * scaleX);
   const double dy = static_cast<float>((b.y - a.y) * scaleY);
   if (std::abs(dx) < 0.000001 && std::abs(dy) < 0.000001)
      return 0.f;
   return static_cast<float>(std::atan2(dy, dx) * 180.0 / kPi);
}

// ---- PathAnimMover ----

ProPathMover::ProPathMover(const ProPathSettings& settings, const ProPathGeometry& geometry)
   : m_settings(settings)
   , m_geometry(geometry)
{
   Reset();
}

void ProPathMover::SetSnippetSize(float w, float h)
{
   m_snippetW = w;
   m_snippetH = h;
   m_switchCheckedD = FrontDistance();
}

double ProPathMover::FrontOffset() const
{
   if (m_snippetW <= 0.f || m_snippetH <= 0.f)
      return 0.0;
   const double degrees = m_settings.rotate ? m_settings.rotateOffset : m_geometry.AngleAt(m_current);
   const double radians = degrees * kPi / 180.0;
   return m_snippetW / 2.0 * std::abs(std::cos(radians)) + m_snippetH / 2.0 * std::abs(std::sin(radians));
}

double ProPathMover::StopDistance(int index) const
{
   if (StopCount() == 0)
      return 0.0;
   index = std::max(0, std::min(StopCount() - 1, index));
   return m_settings.stops[index] * m_geometry.Length();
}

void ProPathMover::Reset()
{
   m_running = false;
   m_targetStop = 0;
   m_current = StopDistance(m_targetStop);
   m_target = m_current;
   m_switchCheckedD = FrontDistance();
   m_endCheckedD = m_current;
   m_bounceMs = -1.0;
   m_moveFrom = m_current;
}

bool ProPathMover::TakeEndReached()
{
   const double fromD = m_endCheckedD;
   const double toD = m_current;
   m_endCheckedD = m_current;
   const double length = m_geometry.Length();
   if (length <= 0.0 || toD <= fromD + 0.000001)
      return false;
   if (m_geometry.Closed())
      return std::floor((toD + 0.000001) / length) > std::floor((fromD + 0.000001) / length);
   return toD >= length - 0.01 && fromD < length - 0.01;
}

vector<int> ProPathMover::TakeSwitchHits()
{
   vector<int> hits;
   const double fromD = m_switchCheckedD;
   const double toD = FrontDistance();
   m_switchCheckedD = toD;
   if (m_settings.switches.empty() || std::abs(toD - fromD) < 0.000001)
      return hits;
   const double length = m_geometry.Length();
   if (length <= 0.0)
      return hits;
   const bool forward = toD > fromD;
   const double low = std::min(fromD, toD);
   const double high = std::max(fromD, toD);
   vector<std::pair<double, int>> found;
   for (const ProPathSwitch& sw : m_settings.switches)
   {
      const double spot = sw.position * length;
      if (m_geometry.Closed())
      {
         // CLng(Math.Floor(...)): Floor gives an integral value, CLng keeps it
         long long k = static_cast<long long>(std::floor((low - spot) / length));
         int guard = 0;
         do
         {
            const double d = spot + k * length;
            if (d > high)
               break;
            const bool inside = forward ? (d > low && d <= high) : (d >= low && d < high);
            if (inside)
               found.emplace_back(d, sw.switchId);
            k++;
            guard++;
         } while (guard < 1000);
      }
      else
      {
         const bool inside = forward ? (spot > low && spot <= high) : (spot >= low && spot < high);
         if (inside)
            found.emplace_back(spot, sw.switchId);
      }
   }
   std::stable_sort(found.begin(), found.end(), [forward](const auto& a, const auto& b) { return forward ? a.first < b.first : b.first < a.first; });
   for (const auto& item : found)
      hits.push_back(item.second);
   return hits;
}

bool ProPathMover::IsMoving() const { return m_running || std::abs(m_target - m_current) > 0.0001 || m_bounceMs >= 0.0; }

double ProPathMover::TargetFor(int index) const
{
   const double stopD = StopDistance(index);
   if (!m_geometry.Closed())
      return stopD;
   const double length = m_geometry.Length();
   const double baseD = m_geometry.NormalizeDistance(m_target);
   double forward = stopD - baseD;
   if (forward < 0.0)
      forward += length;
   if (forward < 0.0001)
      return m_target;
   return m_target + forward;
}

void ProPathMover::GoToStop(int stopNumber)
{
   if (StopCount() == 0)
      return;
   const int index = std::max(0, std::min(StopCount() - 1, stopNumber - 1));
   m_running = false;
   m_target = TargetFor(index);
   m_targetStop = index;
   BeginMove();
}

void ProPathMover::StepBy(int delta)
{
   if (StopCount() == 0 || delta == 0)
      return;
   m_running = false;
   int index = m_targetStop + delta;
   if (m_geometry.Closed())
      index = ((index % StopCount()) + StopCount()) % StopCount();
   else
      index = std::max(0, std::min(StopCount() - 1, index));
   if (index == m_targetStop)
      return;
   m_target = TargetFor(index);
   m_targetStop = index;
   BeginMove();
}

void ProPathMover::Run()
{
   m_running = true;
   m_bounceMs = -1.0;
}

void ProPathMover::Halt()
{
   if (!m_running)
      return;
   m_running = false;
   m_target = m_current;
   const double here = m_geometry.NormalizeDistance(m_current);
   int best = 0;
   double bestGap = 1e308;
   for (int index = 0; index < StopCount(); index++)
   {
      const double gap = std::abs(StopDistance(index) - here);
      if (gap < bestGap)
      {
         bestGap = gap;
         best = index;
      }
   }
   m_targetStop = best;
}

void ProPathMover::Home()
{
   m_running = false;
   const int index = 0;
   if (m_geometry.Closed())
   {
      const double length = m_geometry.Length();
      const double baseD = m_geometry.NormalizeDistance(m_target);
      double forward = StopDistance(index) - baseD;
      if (forward < 0.0)
         forward += length;
      m_target = forward <= length / 2.0 ? m_target + forward : m_target + forward - length;
   }
   else
      m_target = StopDistance(index);
   m_targetStop = index;
   BeginMove();
}

float ProPathMover::MoveSpeed() const
{
   if (m_settings.mode == ProPathMode::PopDrop && m_targetStop == 0 && m_settings.returnSpeed >= 0.f)
      return m_settings.returnSpeed;
   return m_settings.speed;
}

void ProPathMover::BeginMove()
{
   m_bounceMs = -1.0;
   m_moveFrom = m_current;
   if (MoveSpeed() <= 0.f && std::abs(m_target - m_current) > 0.0001)
   {
      m_current = m_target;
      Landed();
   }
}

void ProPathMover::Landed()
{
   m_bounceMs = -1.0;
   if (m_settings.mode != ProPathMode::PopDrop || m_settings.bounce <= 0)
      return;
   const double travel = m_current - m_moveFrom;
   if (std::abs(travel) < 0.5)
      return;
   m_bounceAmount = -travel * 0.06 * std::max(0, std::min(100, m_settings.bounce)) / 100.0;
   m_bounceMs = 0.0;
}

double ProPathMover::BounceOffset() const
{
   if (m_bounceMs < 0.0)
      return 0.0;
   return m_bounceAmount * std::exp(-m_bounceMs / 60.0) * std::abs(std::sin(kPi * m_bounceMs / 80.0));
}

bool ProPathMover::Advance(double elapsedMs)
{
   constexpr double bounceTime = 240.0;
   if (elapsedMs <= 0.0)
      return false;
   double stepD = m_settings.speed * elapsedMs / 1000.0;
   if (m_running)
   {
      if (m_settings.speed <= 0.f)
         stepD = m_geometry.Length() / 2.0;
      double nextD = m_current + stepD;
      if (!m_geometry.Closed())
      {
         if (nextD <= 0.0 || nextD >= m_geometry.Length())
         {
            nextD = std::max(0.0, std::min(m_geometry.Length(), nextD));
            m_current = nextD;
            Halt();
            return true;
         }
      }
      m_current = nextD;
      m_target = m_current;
      return true;
   }
   if (std::abs(m_target - m_current) <= 0.0001)
   {
      if (m_bounceMs < 0.0)
         return false;
      m_bounceMs += elapsedMs;
      if (m_bounceMs >= bounceTime)
         m_bounceMs = -1.0;
      return true;
   }
   stepD = MoveSpeed() * elapsedMs / 1000.0;
   if (MoveSpeed() <= 0.f || std::abs(m_target - m_current) <= stepD)
   {
      m_current = m_target;
      Landed();
   }
   else
      m_current += (m_target > m_current ? 1.0 : -1.0) * stepD;
   return true;
}

ProPoint ProPathMover::Position() const { return m_geometry.PositionAt(m_current + BounceOffset()); }

float ProPathMover::Angle(float scaleX, float scaleY) const
{
   if (!m_settings.rotate)
      return 0.f;
   return m_geometry.AngleAt(m_current, scaleX, scaleY) - m_settings.rotateOffset;
}

// ---- PathAnimMagnet ----

static ProPoint RotateBy(ProPoint p, float degrees)
{
   const double r = degrees * kPi / 180.0;
   const double c = std::cos(r), s = std::sin(r);
   return { static_cast<float>(p.x * c - p.y * s), static_cast<float>(p.x * s + p.y * c) };
}

void ProPathMagnet::Reset()
{
   m_carrying = false;
   m_mustSeparate = false;
   m_offsetLocal = {};
   m_returning = false;
}

bool ProPathMagnet::Update(ProPoint carrierCenter, float carrierW, float carrierH, float carrierAngle, const ProRect& riderBounds)
{
   if (m_carrying || m_returning)
      return false;
   const bool touching = Touches(carrierCenter, carrierW, carrierH, carrierAngle, riderBounds);
   if (m_mustSeparate)
   {
      if (!touching)
         m_mustSeparate = false;
      return false;
   }
   if (!touching)
      return false;
   const ProPoint riderCenter { riderBounds.x + riderBounds.w / 2.f, riderBounds.y + riderBounds.h / 2.f };
   m_offsetLocal = RotateBy({ riderCenter.x - carrierCenter.x, riderCenter.y - carrierCenter.y }, -carrierAngle);
   m_carrying = true;
   return true;
}

ProPoint ProPathMagnet::RiderCenter(ProPoint carrierCenter, float carrierAngle) const
{
   const ProPoint offset = RotateBy(m_offsetLocal, carrierAngle);
   return { carrierCenter.x + offset.x, carrierCenter.y + offset.y };
}

void ProPathMagnet::Drop()
{
   if (!m_carrying)
      return;
   m_carrying = false;
   m_mustSeparate = true;
}

bool ProPathMagnet::Touches(ProPoint carrierCenter, float carrierW, float carrierH, float carrierAngle, const ProRect& riderBounds)
{
   if (carrierW <= 0.f || carrierH <= 0.f || riderBounds.w <= 0.f || riderBounds.h <= 0.f)
      return false;
   const float hw = carrierW / 2.f, hh = carrierH / 2.f;
   const auto offset = [](ProPoint a, ProPoint b) { return ProPoint { a.x + b.x, a.y + b.y }; };
   const ProPoint carrier[4] = { offset(carrierCenter, RotateBy({ -hw, -hh }, carrierAngle)), offset(carrierCenter, RotateBy({ hw, -hh }, carrierAngle)),
      offset(carrierCenter, RotateBy({ hw, hh }, carrierAngle)), offset(carrierCenter, RotateBy({ -hw, hh }, carrierAngle)) };
   const float right = riderBounds.x + riderBounds.w, bottom = riderBounds.y + riderBounds.h;
   const ProPoint rider[4] = { { riderBounds.x, riderBounds.y }, { right, riderBounds.y }, { right, bottom }, { riderBounds.x, bottom } };
   const ProPoint axes[4] = { { 1.f, 0.f }, { 0.f, 1.f }, RotateBy({ 1.f, 0.f }, carrierAngle), RotateBy({ 0.f, 1.f }, carrierAngle) };
   for (const ProPoint& axis : axes)
   {
      double minA = 1e308, maxA = -1e308, minB = 1e308, maxB = -1e308;
      for (const ProPoint& p : carrier)
      {
         const double v = static_cast<float>(p.x * axis.x + p.y * axis.y); // Single math, as the reference
         minA = std::min(minA, v);
         maxA = std::max(maxA, v);
      }
      for (const ProPoint& p : rider)
      {
         const double v = static_cast<float>(p.x * axis.x + p.y * axis.y); // Single math, as the reference
         minB = std::min(minB, v);
         maxB = std::max(maxB, v);
      }
      if (maxA < minB || maxB < minA)
         return false;
   }
   return true;
}

// ---- Runtime (B2SPictureBox path members, B2SData.PathAnimTriggerChanged) ----

static ProMotion& Motion(B2SBulb& bulb) { return bulb.m_pro->rt.motion; }

B2SProPathSystem::B2SProPathSystem(B2STable& table, B2SProMotionSystem& motion)
   : m_table(table)
   , m_motion(motion)
{
   // formBackglass.LoadB2SData: Path Animation only on backglass snippets (IsOnBackglass)
   for (auto& bulbPtr : table.m_backglassIlluminations)
   {
      B2SBulb* const bulb = bulbPtr.get();
      if (!bulb->m_pro || !bulb->m_pro->pathAnim)
         continue;
      auto item = std::make_unique<Item>();
      item->bulb = bulb;
      item->settings = std::make_unique<ProPathSettings>(*bulb->m_pro->pathAnim);
      m_items.push_back(std::move(item));
   }
   // StartPathAnimation (formBackglass_Shown)
   for (auto& itemPtr : m_items)
   {
      Item& item = *itemPtr;
      const ProPathSettings& s = *item.settings;
      item.geometry = std::make_unique<ProPathGeometry>(s.points, s.closed, s.smooth);
      item.mover = std::make_unique<ProPathMover>(s, *item.geometry);
      // Width/Height are the authored image-pixel size; its front trips track switches
      item.mover->SetSnippetSize(static_cast<float>(item.bulb->m_width), static_cast<float>(item.bulb->m_height));
      item.magnet.Reset();
      item.rider = nullptr;
      if (s.carryId > 0)
         for (auto& bulbPtr : table.m_backglassIlluminations)
            if (bulbPtr->m_pro && bulbPtr->m_pro->id == s.carryId && bulbPtr.get() != item.bulb)
            {
               item.rider = bulbPtr.get();
               break;
            }
      ProBulbRuntime& rt = item.bulb->m_pro->rt;
      rt.pathAnim = true;
      rt.motion.active = true; // Drawn at its runtime rectangle
      if (item.rider != nullptr)
      {
         item.rider->m_pro->rt.pathRider = true;
         item.rider->m_pro->rt.motion.active = true;
      }
      // Trigger sources the ROM polling reads (CollectPathAnimTriggerIDs)
      const auto addSource = [this](const ProPathTrigger& t)
      {
         if (t.IsSet() && t.type != 3)
            m_edges[{ t.type, t.id }];
      };
      switch (s.mode)
      {
      case ProPathMode::GoToStop:
         for (const ProPathTrigger& t : s.stopTriggers)
            addSource(t);
         break;
      case ProPathMode::StepStops: addSource(s.forwardTrigger); break;
      case ProPathMode::RunStop: addSource(s.runTrigger); break;
      case ProPathMode::PositionValue: addSource(s.valueTrigger); break;
      case ProPathMode::PopDrop: addSource(s.runTrigger); break;
      }
      addSource(s.homeTrigger);
      if (s.carryId > 0)
         addSource(s.dropTrigger);
   }
}

void B2SProPathSystem::BindTriggers(const Resolver& resolver)
{
   for (auto& [key, edge] : m_edges)
   {
      const B2SRomIDType type = key.first == 1 ? B2SRomIDType::Solenoid : key.first == 2 ? B2SRomIDType::Lamp : B2SRomIDType::Switch;
      edge.updater = resolver(type, key.second, &edge.value);
   }
}

// B2SData.PathAnimTriggerChanged: every source reports its current value; edges are found here
void B2SProPathSystem::TriggerChanged(int type, int id, int value)
{
   if (m_items.empty() || id <= 0)
      return;
   const int key = type * 100000 + id;
   int previous = 0;
   if (const auto it = m_states.find(key); it != m_states.end())
      previous = it->second;
   if (previous == value)
      return;
   m_states[key] = value;
   for (auto& item : m_items)
      HandleTrigger(*item, type, id, value, previous);
}

static bool Matches(const ProPathTrigger& t, int type, int id) { return t.IsSet() && t.type == type && t.id == id; }

void B2SProPathSystem::HandleTrigger(Item& item, int type, int id, int value, int previous)
{
   const ProPathSettings& s = *item.settings;
   ProPathMover& mover = *item.mover;
   const bool rising = previous == 0 && value != 0;
   bool acted = false;
   switch (s.mode)
   {
   case ProPathMode::GoToStop:
      if (rising)
         for (int index = 0; index < static_cast<int>(s.stopTriggers.size()); index++)
            if (Matches(s.stopTriggers[index], type, id))
            {
               mover.GoToStop(index + 1);
               acted = true;
               break;
            }
      break;
   case ProPathMode::StepStops:
      if (rising && Matches(s.forwardTrigger, type, id))
      {
         mover.StepBy(1);
         acted = true;
      }
      break;
   case ProPathMode::RunStop:
      // Motor: runs while the trigger is on, stops when it goes off
      if (Matches(s.runTrigger, type, id))
      {
         if (rising)
         {
            mover.Run();
            acted = true;
         }
         else if (value == 0)
         {
            mover.Halt();
            acted = true;
         }
      }
      break;
   case ProPathMode::PositionValue:
      if (value > 0 && Matches(s.valueTrigger, type, id))
      {
         mover.GoToStop(value);
         acted = true;
      }
      break;
   case ProPathMode::PopDrop:
      // Pop up / drop: to the end while the trigger is on, back to the start when it turns off
      if (Matches(s.runTrigger, type, id))
      {
         if (rising)
         {
            mover.GoToStop(mover.StopCount());
            acted = true;
         }
         else if (value == 0 && previous != 0)
         {
            mover.GoToStop(1);
            acted = true;
         }
      }
      break;
   }
   if (rising && Matches(s.homeTrigger, type, id))
   {
      mover.Home();
      acted = true;
   }
   if (rising && s.carryId > 0 && Matches(s.dropTrigger, type, id) && item.magnet.Carrying())
   {
      DropRider(item);
      acted = true;
   }
   // A jump moves at once (Pop up / drop can jump back at its own speed)
   if (acted && (s.speed <= 0.f || s.mode == ProPathMode::PopDrop))
      item.applyPending = true;
}

void B2SProPathSystem::Update(B2SServer* server, float elapsedS)
{
   if (m_items.empty())
      return;
   if (server != nullptr)
      m_server = server;

   // ROM sources (Server.ChangedLamps / ChangedSolenoids, formBackglass switch polling)
   for (auto& [key, edge] : m_edges)
   {
      edge.updater();
      if (edge.value < 0.f)
         continue;
      // Lamps: state above the threshold; solenoids: non zero; switches: closed
      const int value = key.first == 2 ? (edge.value >= 0.5f ? 1 : 0) : (edge.value > 0.f ? 1 : 0);
      TriggerChanged(key.first, key.second, value);
   }
   // B2SSetData ids (every write reports its value; edges are found in TriggerChanged)
   if (server != nullptr)
   {
      vector<int> ids;
      const auto addId = [&ids](const ProPathTrigger& t)
      {
         if (t.IsSet() && t.type == 3 && std::find(ids.begin(), ids.end(), t.id) == ids.end())
            ids.push_back(t.id);
      };
      for (auto& itemPtr : m_items)
      {
         const ProPathSettings& s = *itemPtr->settings;
         switch (s.mode)
         {
         case ProPathMode::GoToStop:
            for (const ProPathTrigger& t : s.stopTriggers)
               addId(t);
            break;
         case ProPathMode::StepStops: addId(s.forwardTrigger); break;
         case ProPathMode::RunStop: addId(s.runTrigger); break;
         case ProPathMode::PositionValue: addId(s.valueTrigger); break;
         case ProPathMode::PopDrop: addId(s.runTrigger); break;
         }
         addId(s.homeTrigger);
         if (s.carryId > 0)
            addId(s.dropTrigger);
      }
      for (const int id : ids)
      {
         float value = 0.f;
         uint64_t stamp = 0;
         if (!server->GetScriptedLampState(id, value, &stamp))
            continue;
         uint64_t& last = m_b2sStamps[id];
         if (stamp == last)
            continue;
         last = stamp;
         TriggerChanged(3, id, static_cast<int>(value));
      }
   }

   // PathTimer_Tick (the Server timer caps one step at 100 ms)
   const double elapsedMs = std::min(100.0, static_cast<double>(elapsedS) * 1000.0);
   for (auto& itemPtr : m_items)
   {
      Item& item = *itemPtr;
      ProPathMover& mover = *item.mover;
      if (!item.prepared)
      {
         item.prepared = true;
         ApplyPosition(item);
      }
      const bool pending = item.applyPending;
      item.applyPending = false;
      if (mover.Advance(elapsedMs) || pending)
         ApplyPosition(item);
      else if (!item.magnet.Carrying())
         // Parked and empty: a rider can still roll into the magnet
         UpdateMagnet(item);
      // Back at the start after a drop: the magnet is on again
      if (item.magnet.Returning() && !mover.IsMoving())
         item.magnet.ReturnFinished();
   }
}

// ApplyPathPosition (authored coordinates: the image-to-screen scale is applied when drawing)
void B2SProPathSystem::ApplyPosition(Item& item)
{
   ProPathMover& mover = *item.mover;
   const ProPoint p = mover.Position();
   ProMotion& m = Motion(*item.bulb);
   m.w = static_cast<float>(item.bulb->m_width);
   m.h = static_cast<float>(item.bulb->m_height);
   m.x = p.x - m.w / 2.f;
   m.y = p.y - m.h / 2.f;
   ProBulbRuntime& rt = item.bulb->m_pro->rt;
   rt.pathAngle = mover.Angle();
   rt.pathTurned = item.settings->rotate && std::abs(rt.pathAngle) > 0.01f;
   UpdateMagnet(item);
   // Magnet auto-drop: let go on arriving at the end of the path
   if (mover.TakeEndReached() && item.settings->dropAtEnd && item.magnet.Carrying())
      DropRider(item);
   // Track switches the snippet just crossed go to the table (B2SData.PulsePhysicsSwitch)
   for (const int switchId : mover.TakeSwitchHits())
      if (m_server != nullptr)
         m_server->PulseSwitch(switchId);
}

// UpdatePathMagnet: picks the rider up by touch, keeps a carried rider at its spot
void B2SProPathSystem::UpdateMagnet(Item& item)
{
   if (item.rider == nullptr || !item.prepared)
      return;
   const ProPathMover& mover = *item.mover;
   const ProPoint center = mover.Position();
   const float angle = mover.Angle();
   if (!item.magnet.Carrying())
   {
      const ProMotion& r = Motion(*item.rider);
      if (r.w <= 0.f || r.h <= 0.f)
         return;
      if (!item.magnet.Update(center, mover.SnippetW(), mover.SnippetH(), angle, ProRect { r.x, r.y, r.w, r.h }))
         return;
      holdPhysicsBall(*item.rider);
   }
   m_motion.SetMotionPathPosition(*item.rider, item.magnet.RiderCenter(center, angle));
}

// DropPathMagnetRider: lets the rider go where it is; a physics ball falls from rest
void B2SProPathSystem::DropRider(Item& item)
{
   if (item.rider == nullptr || !item.magnet.Carrying())
      return;
   item.magnet.Drop();
   releasePhysicsBall(*item.rider);
   if (item.settings->returnAfterDrop)
   {
      // Magnet off on the way back to start
      item.magnet.StartReturn();
      item.mover->Home();
   }
}

}
