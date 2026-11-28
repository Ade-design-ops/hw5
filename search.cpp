/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>
#include <set>

struct Key
{
  int signal; 
  int pos;
  int robot;
  bool operator<(const Key &o) const
  {
    if(signal != o.signal){
      return signal>o.signal;
    }
    if(pos != o.pos){
      return pos<o.pos;
    }
    return robot<o.robot;

  }
};

Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  const int N = mothership.getRobotCount();
  const int WINDOW= 500;
  const int CHUNK= 1000;
  

  std::vector<int> lastSegment(N, TETHER_LENGTH);

  for(const Location &abyss : mothership.getAbysses()){
    lastSegment[abyss.robot] = std::min(lastSegment[abyss.robot], abyss.segment - 1);
  }

  std::vector<std::vector<int>> debris(N);
  std::vector<int> signal(N,0);
  auto countNear = [&](int path, int center)
  {
    const std::vector<int> &v = debris[path];
    auto lo = std::lower_bound(v.begin(), v.end(), center - WINDOW);
    auto hi = std::upper_bound(v.begin(), v.end(), center + WINDOW);
    return static_cast<int>(hi-lo);

  };
  auto recompute = [&](int r)
  {
    int pos = mothership.getRobotPosition(r);
    int left = (r + N - 1) % N;
    int right = (r + 1) % N;
    int total = countNear(r,pos);

    if(left != r){
      total += countNear(left,pos);
    }
    if(right != r && right != left){
      total += countNear(right,pos);
    }
    signal[r] = total;
  };

  std::set<Key>candidates;
  std::vector<Key> stored(N);
  std::vector<char> inSet(N,0);

  auto refresh = [&](int r)
  {
    if(inSet[r]){
      candidates.erase(stored[r]);
      inSet[r] = 0;
    }
    int pos = mothership.getRobotPosition(r);

    if (pos>=lastSegment[r]){
      return;
    }
    stored[r] = Key{signal[r], pos, r};
    candidates.insert(stored[r]);
    inSet[r] = 1;
  };

  for ( int r = 0; r<N; ++r){
    refresh(r);
  }

  int active = -1;

  

  while (!candidates.empty())
  {
    int best = candidates.begin()->robot;

    if(active != -1 && inSet[active] && signal[active] > 0  && signal[active] >= signal[best]){
      best = active;
    }

    if(best != active){
      mothership.switchToRobot(best);
      active = best;
    }

    int pos = mothership.getRobotPosition(best);
    const int target = std::min(lastSegment[best], pos + CHUNK);

    while(pos<target)
    {
      int dist = std::min(MAX_SEGMENTS_PER_DRIVE, target - pos);
      DriveResult result = mothership.driveActiveRobot(dist);
      pos = mothership.getRobotPosition(best);

      if(result.reason == DriveStopReason::ShipwreckFound){
        return SearchResult{true, Location{best, pos}};
      }

      if(result.reason == DriveStopReason::DebrisFound)
      {
        debris[best].push_back(pos);
      }
    }
    int left = (best + N - 1) % N;
    int right = (best + 1) % N;
    recompute(left);
    recompute(best);
    recompute(right);
    refresh(left);
    refresh(best);
    refresh(right);
    }
    return SearchResult{false, Location{}};
}
