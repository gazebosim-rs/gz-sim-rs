// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
impl TreePool<ContactTreeSpec> {
    pub(in crate::floating_tree) fn contained_cold(
        exe: &Path,
        l: std::sync::Arc<Ledger>,
        width: u8,
        s: ContactTreeSpec,
    ) -> Result<Self> {
        Self::fresh(
            exe,
            crate::floating_tree::fleet_session::FleetSession::Contained(l),
            width,
            s,
        )
    }
    pub(in crate::floating_tree) fn contained_restore(
        exe: &Path,
        l: std::sync::Arc<Ledger>,
        s: ContactTreeSpec,
        c: Cut,
    ) -> Result<Self> {
        Self::open(
            exe,
            crate::floating_tree::fleet_session::FleetSession::Contained(l),
            s,
            c,
        )
    }
    pub(in crate::floating_tree) fn native_cut(&self) -> &Cut {
        &self.cut
    }
    pub(in crate::floating_tree) fn geometry(
        &mut self,
        ids: &[u64],
    ) -> Result<Vec<([f64; 3], f64)>> {
        let tick = self.cut.tick();
        let generation = self.cut.generation;
        let owner = self.cut.owner;
        let v: Answer = self.peer(owner)?.call_typed(
            tick,
            Request {
                generation,
                action: Action::SphereGeometry(ids.to_vec()),
            },
        )?;
        let Answer::Geometry(s) = v else {
            return Err(invalid("missing native contact sphere bounds"));
        };
        if s.len() != ids.len() {
            return Err(invalid("missing native contact sphere bounds"));
        }
        // ContactTreeSpec uses centered sphere colliders. Their world centers are
        // the accepted link origins, including when the inertial centers differ.
        for (&id, &(center, radius)) in ids.iter().zip(&s) {
            let i = self.spec.tree.link_index(id)?;
            if center != self.observation().links[i].position
                || radius != self.spec.tree.links[i].radius
            {
                return Err(invalid(
                    "native contact sphere differs from the accepted link",
                ));
            }
        }
        Ok(s)
    }
    /// Recompute all cross-link mobility blocks at this accepted physical interval.
    pub fn sample_contact_points_at(
        &mut self,
        epoch: u64,
        tick: u64,
        sites: &[ArticulatedPointSite],
    ) -> Result<ContactPointCertificate> {
        self.check_interval(epoch, tick)?;
        let topo = &self.spec.tree;
        if sites.is_empty()
            || sites.len() > crate::floating_tree::contact::MAX_SITES
            || sites.iter().any(|s| {
                !s.local_point.iter().all(|x| x.is_finite())
                    || topo.links.binary_search_by_key(&s.link, |l| l.id).is_err()
            })
        {
            return Err(invalid(
                "unknown contact point link, nonfinite offset or invalid site count",
            ));
        }
        let (generation, owner, source) = (
            self.cut.generation,
            self.cut.owner,
            self.cut.snapshot.digest,
        );
        let request = || Request {
            generation,
            action: Action::SamplePoints(sites.to_vec()),
        };
        let answer = match self.peer(owner)?.call_typed::<_, Answer>(tick, request()) {
            Ok(v) => v,
            Err(e) => {
                self.recover()?;
                if !matches!(e, ArticulationError::Io(_)) {
                    return Err(e);
                }
                let v = self.peer(owner)?.call_typed(tick, request());
                if v.is_err() {
                    self.recover()?;
                }
                v?
            }
        };
        let Answer::Basis(basis) = answer else {
            return Err(invalid("missing native mobility sample"));
        };
        basis.check(sites.len(), self.spec.tree.links.len())?;
        // A square, finite mobility matrix can still describe a different pad or
        // an earlier pose. Tie its ordered sample points to the committed links
        // before sealing the result for contact planning.
        let mut check_native_velocity = false;
        for ((site, reported), sampled_velocity) in
            sites.iter().zip(&basis.world_points).zip(&basis.velocities)
        {
            let index = self.spec.tree.link_index(site.link)?;
            let link = &self.observation().links[index];
            let origin = glam::DVec3::from(link.position);
            let offset = glam::DVec3::from(site.local_point);
            let rotation = glam::DQuat::from_array(link.orientation);
            let point = origin + rotation * offset;
            let scale = origin
                .abs()
                .max(glam::DVec3::splat(offset.abs().max_element().max(1.)));
            if !point.is_finite()
                || !(point - glam::DVec3::from(*reported))
                    .abs()
                    .cmple(scale * (128. * f64::EPSILON))
                    .all()
            {
                return Err(invalid(
                    "native contact sample differs from the requested point",
                ));
            }
            let com = glam::DVec3::from(self.spec.tree.links[index].inertia_center);
            let linear = glam::DVec3::from(link.velocity);
            let angular = glam::DVec3::from(link.angular_velocity).cross(rotation * (offset - com));
            let velocity = linear + angular;
            let tolerance = (linear.abs() + angular.abs() + glam::DVec3::ONE) * 1e-9;
            check_native_velocity |= !velocity.is_finite()
                || !tolerance.is_finite()
                || !(velocity - glam::DVec3::from(*sampled_velocity))
                    .abs()
                    .cmple(tolerance)
                    .all();
        }
        let seal = basis.seal(source, generation, tick, sites);
        if check_native_velocity {
            // The native solver obtains point speeds from its reduced coordinates.
            // Resolve any disagreement with rigid-body kinematics from the accepted
            // solver state, including the off-center inertia and coupled joints.
            let mut native = TreeWorld::restore(&self.spec, &self.cut.snapshot)?;
            let expected = native.point_basis(sites)?;
            if expected.seal(source, generation, tick, sites) != seal {
                return Err(invalid(
                    "native contact velocity differs from the committed link",
                ));
            }
        }
        Ok(ContactPointCertificate {
            epoch,
            tick,
            generation,
            source,
            session: self.contact_session.expect("contact session"),
            seal,
            sites: sites.to_vec(),
            basis,
        })
    }
    /// Apply all signed world point impulses in one native operation and advance one interval.
    /// A stale solver cut, changed pending effort, ownership transfer or new controller requires a fresh sample.
    pub fn advance_with_contact_impulses(
        &mut self,
        cert: &ContactPointCertificate,
        impulses: &[[f64; 3]],
    ) -> Result<ContactImpulseReceipt> {
        self.accept_points(cert, impulses, true)
    }
    pub(in crate::floating_tree) fn accept_points(
        &mut self,
        cert: &ContactPointCertificate,
        impulses: &[[f64; 3]],
        advance: bool,
    ) -> Result<ContactImpulseReceipt> {
        self.check_interval(cert.epoch, cert.tick)?;
        if Some(cert.session) != self.contact_session
            || self.cut.generation != cert.generation
            || self.cut.snapshot.digest != cert.source
        {
            return Err(invalid(
                "stale contact sample session, generation or complete native image",
            ));
        }
        if impulses.len() != cert.sites.len() || !impulses.iter().flatten().all(|v| v.is_finite()) {
            return Err(invalid("invalid signed contact impulse vector"));
        }
        let mut accepted = None;
        self.transact(|p, c| {
            let next = c
                .tick()
                .checked_add(u64::from(advance))
                .ok_or(invalid("contact tree clock exhausted"))?;
            let answer: Answer = p.peer(c.owner)?.call_typed(
                c.tick(),
                Request {
                    generation: c.generation,
                    action: Action::CommitPoints {
                        sites: cert.sites.clone(),
                        certificate: cert.seal,
                        impulses: impulses.to_vec(),
                        advance,
                    },
                },
            )?;
            let Answer::Applied(snapshot, receipt) = answer else {
                return Err(invalid("missing native impulse receipt"));
            };
            if snapshot.state.tick != next || receipt.after_velocities.len() != impulses.len() {
                return Err(invalid("invalid native impulse velocity count or clock"));
            }
            if advance {
                snapshot.check_step_controls(&c.snapshot)?;
            } else {
                // An impulse changes velocities immediately. Pending joint effort
                // is consumed only when the actuator clock advances.
                let command = |joint: &FloatingTreeJointState| {
                    (joint.joint_id, joint.pending_effort.map(f64::to_bits))
                };
                if snapshot.state.joints.iter().map(command).ne(c
                    .snapshot
                    .state
                    .joints
                    .iter()
                    .map(command))
                {
                    return Err(invalid("contact impulse changed a pending joint effort"));
                }
            }
            let mut work = crate::floating_tree::contact::ContactWork::default();
            for (site, &incoming) in cert.basis.velocities.iter().enumerate() {
                receipt.check_site(
                    &cert.basis,
                    site,
                    incoming.into(),
                    impulses.iter().copied(),
                    &mut work,
                )?;
            }
            work.check(receipt.kinetic_energy_change)?;
            c.snapshot = *snapshot;
            accepted = Some(receipt);
            boundary("contact-tree-native-prepared");
            Ok(())
        })?;
        accepted.ok_or(invalid("native contact interval has no receipt"))
    }
}

#[cfg(all(test, unix))]
#[path = "../../../tests/private/contact_tree_receipts.rs"]
mod receipt_tests;
