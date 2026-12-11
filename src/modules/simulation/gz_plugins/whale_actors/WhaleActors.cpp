/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file WhaleActors.cpp
 *
 * Gazebo system that animates px4-mpc's whale_sim whales smoothly: Gazebo actors, moved and
 * posed every simulation step.
 *
 * whale_sim spawns one actor per whale (skin and animation: the glb written by px4-mpc's
 * whale_actor.py, whose single clip holds all the whale's poses: swim cycles at many turn bends
 * and two fin poses, fin changes, dive arches) and publishes gz.msgs.Pose_V on <topic> (default
 * /whale_sim/actors) at ~20 Hz:
 *   - header stamp: the sim time of the states;
 *   - one pose per whale: name = actor name, world pose, and header data
 *     "s" = [base, offset, period, rate]: the clip time base + offset (s), advancing at rate
 *     (s per s), wrapped into [0, period) when period > 0, held in [0, -period] when period < 0.
 * Each step this system takes every whale's state at (sim time - <delay>): the pose interpolated
 * between the messages bracketing it (extrapolated briefly when none is newer), the clip time
 * advanced from the latest message before it. It sets the actor's TrajectoryPose and
 * AnimationTime to them, as gz-sim's FollowActor drives actors, so motion and the tail beat are
 * smooth at the render rate, not stepped at the message rate. Whales without messages are left
 * alone.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace custom
{

class WhaleActors : public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
	{
		std::string topic = "/whale_sim/actors";

		if (sdf && sdf->HasElement("topic")) {
			topic = sdf->Get<std::string>("topic");
		}

		if (sdf && sdf->HasElement("delay")) {
			_delay = sdf->Get<double>("delay");
		}

		_node.Subscribe(topic, &WhaleActors::onMessage, this);
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
	{
		if (info.paused) {
			return;
		}

		const double now = std::chrono::duration<double>(info.simTime).count();
		std::map<std::string, std::deque<Sample>> samples;
		{
			std::lock_guard<std::mutex> lock(_mutex);
			samples = _samples;
		}

		for (const auto &[name, buffer] : samples) {
			if (buffer.empty()) {
				continue;
			}

			const gz::sim::Entity entity = actorEntity(ecm, name, buffer.back().pose);

			if (entity == gz::sim::kNullEntity) {
				continue;
			}

			const double t = now - _delay;
			const gz::math::Pose3d pose = poseAt(buffer, t);
			auto *trajectory = ecm.Component<gz::sim::components::TrajectoryPose>(entity);
			auto *animation = ecm.Component<gz::sim::components::AnimationTime>(entity);

			if (trajectory == nullptr || animation == nullptr) {
				continue;
			}

			*trajectory = gz::sim::components::TrajectoryPose(pose);
			ecm.SetChanged(entity, gz::sim::components::TrajectoryPose::typeId,
				       gz::sim::ComponentState::OneTimeChange);
			*animation = gz::sim::components::AnimationTime(
					     std::chrono::duration_cast<std::chrono::steady_clock::duration>(
						     std::chrono::duration<double>(clipTimeAt(buffer, t))));
			ecm.SetChanged(entity, gz::sim::components::AnimationTime::typeId,
				       gz::sim::ComponentState::OneTimeChange);
		}
	}

private:
	struct Sample {
		double t{0.0};
		gz::math::Pose3d pose;
		double base{0.0}, offset{0.0}, period{0.0}, rate{0.0};
	};

	void onMessage(const gz::msgs::Pose_V &msg)
	{
		const double t = msg.header().stamp().sec() + 1e-9 * msg.header().stamp().nsec();
		std::lock_guard<std::mutex> lock(_mutex);

		for (const auto &p : msg.pose()) {
			Sample s;
			s.t = t;
			s.pose = gz::math::Pose3d(p.position().x(), p.position().y(), p.position().z(),
						  p.orientation().w(), p.orientation().x(), p.orientation().y(),
						  p.orientation().z());

			for (const auto &d : p.header().data()) {
				if (d.key() == "s" && d.value_size() >= 4) {
					s.base = std::stod(d.value(0));
					s.offset = std::stod(d.value(1));
					s.period = std::stod(d.value(2));
					s.rate = std::stod(d.value(3));
				}
			}

			auto &buffer = _samples[p.name()];

			if (!buffer.empty() && t < buffer.back().t - 1.0) {
				buffer.clear();  // the simulation was reset
			}

			if (!buffer.empty() && t <= buffer.back().t) {
				continue;
			}

			buffer.push_back(s);

			while (buffer.size() > 16) {
				buffer.pop_front();
			}
		}
	}

	/** The pose at time t: interpolated between the samples bracketing it, extrapolated for up
	 * to 0.2 s past the newest one (from the two newest), held before the oldest. */
	static gz::math::Pose3d poseAt(const std::deque<Sample> &buffer, double t)
	{
		if (buffer.size() == 1 || t <= buffer.front().t) {
			return buffer.front().pose;
		}

		size_t i = 1;

		while (i < buffer.size() - 1 && buffer[i].t < t) {
			++i;
		}

		const Sample &a = buffer[i - 1], &b = buffer[i];
		const double span = b.t - a.t;
		const double f = span > 1e-6 ? std::max((std::min(t, b.t + 0.2) - a.t) / span, 0.0) : 1.0;
		gz::math::Pose3d pose;
		pose.Pos() = a.pose.Pos() + (b.pose.Pos() - a.pose.Pos()) * f;
		pose.Rot() = f <= 1.0 ? gz::math::Quaterniond::Slerp(f, a.pose.Rot(), b.pose.Rot(), true)
			     : extrapolate(a.pose.Rot(), b.pose.Rot(), f);
		return pose;
	}

	/** The clip time at time t: from the newest sample at or before t (the oldest if none),
	 * advanced at its rate for up to 0.3 s and wrapped or held as its period says. */
	static double clipTimeAt(const std::deque<Sample> &buffer, double t)
	{
		const Sample *s = &buffer.front();

		for (const auto &b : buffer) {
			if (b.t <= t) {
				s = &b;
			}
		}

		double x = s->offset + s->rate * std::clamp(t - s->t, 0.0, 0.3);

		if (s->period > 0.0) {
			x -= s->period * std::floor(x / s->period);

		} else if (s->period < 0.0) {
			x = std::clamp(x, 0.0, -s->period);
		}

		return s->base + x;
	}

	/** Rotation continued past b at the a -> b rate, f (> 1) in units of a -> b. */
	static gz::math::Quaterniond extrapolate(const gz::math::Quaterniond &a,
			const gz::math::Quaterniond &b, double f)
	{
		gz::math::Quaterniond step = b * a.Inverse();
		gz::math::Vector3d axis;
		double angle;
		step.AxisAngle(axis, angle);

		if (angle > M_PI) {
			angle -= 2.0 * M_PI;
		}

		return gz::math::Quaterniond(axis, angle * (f - 1.0)) * b;
	}

	/** The actor's entity, set up for this system on first sight (as FollowActor does). */
	gz::sim::Entity actorEntity(gz::sim::EntityComponentManager &ecm, const std::string &name,
				    const gz::math::Pose3d &pose)
	{
		auto it = _entities.find(name);

		if (it != _entities.end()) {
			return it->second;
		}

		gz::sim::Entity found = gz::sim::kNullEntity;
		ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(
			[&](const gz::sim::Entity & e, const gz::sim::components::Actor * actor,
		const gz::sim::components::Name * n) -> bool {
			if (n->Data() != name)
			{
				return true;
			}

			found = e;
			const std::string animation = actor->Data().AnimationCount() > 0 ?
						      actor->Data().AnimationByIndex(0)->Name() : "";
			ecm.CreateComponent(e, gz::sim::components::AnimationName(animation));
			ecm.SetChanged(e, gz::sim::components::AnimationName::typeId,
				       gz::sim::ComponentState::OneTimeChange);
			ecm.CreateComponent(e, gz::sim::components::AnimationTime());
			// the trajectory pose is the whole world pose: zero the actor's own
			ecm.CreateComponent(e, gz::sim::components::Pose(gz::math::Pose3d::Zero));
			ecm.CreateComponent(e, gz::sim::components::TrajectoryPose(pose));
			return false;
		});

		if (found != gz::sim::kNullEntity) {
			_entities.emplace(name, found);
		}

		return found;
	}

	gz::transport::Node _node;
	std::mutex _mutex;
	std::map<std::string, std::deque<Sample>> _samples;
	std::map<std::string, gz::sim::Entity> _entities;
	double _delay{0.075};  // s behind sim time, so that a newer message is usually there
};

}  // namespace custom

GZ_ADD_PLUGIN(custom::WhaleActors, gz::sim::System, custom::WhaleActors::ISystemConfigure,
	      custom::WhaleActors::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(custom::WhaleActors, "custom::WhaleActors")
