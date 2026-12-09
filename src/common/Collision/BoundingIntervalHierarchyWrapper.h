/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef _BIH_WRAP
#define _BIH_WRAP

#include "BoundingIntervalHierarchy.h"
#include "G3D/Array.h"
#include "G3D/Set.h"
#include "G3D/Table.h"
#include <atomic>

// Called when balance() rebuilds a tree; the game sets it once before the first map update (the reach counter)
inline void (*BIHRebuildHook)() = nullptr;
// Set on a thread while it runs a map chunk task (map-chunks MC11): a read there takes the last built tree instead of
// rebuilding a dirty node, so a model removed since is skipped (remove() empties its slot) and one inserted since is
// missing until the next balance(). The chunk pass rebuilds every dirty node before its phases
inline thread_local bool BIHHoldRebuild = false;
// The rebuilds balance() made on this thread; the chunk pass reads it as a difference around its rebuild
inline thread_local uint32 BIHRebuildCount = 0;

template<class T, class BoundsFunc = BoundsTrait<T>>
class BIHWrap
{
    template<class RayCallback>
    struct MDLCallback
    {
        T const* const* objects;
        RayCallback& _callback;
        uint32 objects_size;

        MDLCallback(RayCallback& callback, T const* const* objects_array, uint32 objects_size ) : objects(objects_array), _callback(callback), objects_size(objects_size) { }

        // A slot's model in one atomic load (map-chunks MC12g): remove() may empty the slot from another chunk task's
        // thread; a model read before that stays alive, a model removed inside a chunk phase is freed in the tail
        T const* At(uint32 idx) const
        {
            return std::atomic_ref<T const*>(const_cast<T const*&>(objects[idx])).load(std::memory_order_acquire);
        }

        /// Intersect ray
        bool operator() (G3D::Ray const& ray, uint32 idx, float& maxDist, bool stopAtFirstHit)
        {
            if (idx >= objects_size)
            {
                return false;
            }
            if (T const* obj = At(idx))
            {
                return _callback(ray, *obj, maxDist, stopAtFirstHit);
            }
            return false;
        }

        /// Intersect point
        void operator() (G3D::Vector3 const& p, uint32 idx)
        {
            if (idx >= objects_size)
            {
                return;
            }
            if (T const* obj = At(idx))
            {
                _callback(p, *obj);
            }
        }
    };

    typedef G3D::Array<T const*> ObjArray;

    BIH m_tree;
    ObjArray m_objects;
    G3D::Set<T const*> m_objects_to_push;
    int unbalanced_times;

public:
    BIHWrap() : unbalanced_times(0) { }

    void insert(T const& obj)
    {
        ++unbalanced_times;
        m_objects_to_push.insert(&obj);
    }

    void remove(T const& obj)
    {
        ++unbalanced_times;
        m_objects_to_push.remove(&obj);
        // The built tree indexes m_objects until the next balance(): a read that skips the rebuild (BIHHoldRebuild)
        // must not reach a removed model. The writers run under the dynamic tree's lock; a ray of another chunk task
        // reads the slot without one, so the slot is emptied by one atomic pointer store (MC12g)
        for (int i = 0; i < m_objects.size(); ++i)
            if (m_objects[i] == &obj)
            {
                std::atomic_ref<T const*>(m_objects[i]).store(nullptr, std::memory_order_release);
                break;
            }
    }

    void balance()
    {
        if (unbalanced_times == 0)
        {
            return;
        }

        if (BIHRebuildHook)
            BIHRebuildHook();

        ++BIHRebuildCount;
        unbalanced_times = 0;
        // m_objects_to_push holds every member; only balance() may resize or reorder m_objects (the tree's indices)
        m_objects.fastClear();
        m_objects_to_push.getMembers(m_objects);

        m_tree.build(m_objects, BoundsFunc::GetBounds2);
    }

    template<typename RayCallback>
    void intersectRay(G3D::Ray const& ray, RayCallback& intersectCallback, float& maxDist, bool stopAtFirstHit)
    {
        if (!BIHHoldRebuild)
            balance();

        MDLCallback<RayCallback> temp_cb(intersectCallback, m_objects.getCArray(), m_objects.size());
        m_tree.intersectRay(ray, temp_cb, maxDist, stopAtFirstHit);
    }

    template<typename IsectCallback>
    void intersectPoint(G3D::Vector3 const& point, IsectCallback& intersectCallback)
    {
        if (!BIHHoldRebuild)
            balance();

        MDLCallback<IsectCallback> callback(intersectCallback, m_objects.getCArray(), m_objects.size());
        m_tree.intersectPoint(point, callback);
    }
};

#endif // _BIH_WRAP
