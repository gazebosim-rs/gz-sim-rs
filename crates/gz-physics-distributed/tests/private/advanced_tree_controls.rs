// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

impl GraspTreePool {
    pub(in crate::floating_tree) fn reject_worker_motor_change(
        &mut self,
        joint: u64,
    ) -> Result<()> {
        let tick = self.cut.tick();
        let generation = self.generation();
        let prior = self.cut.snapshot.clone();
        let response: Answer = self.peer(self.owner())?.call_typed(
            tick,
            Request {
                generation,
                action: Action::SetMotor {
                    joint,
                    setting: None,
                },
            },
        )?;
        assert!(matches!(response, Answer::State(_)));
        let err = self
            .advance_with_payload_force(&[], [0., 0., 1.2])
            .expect_err("accepted a cleared motor at a loaded grasp");
        assert!(err.to_string().contains("persistent motor"), "{err}");
        assert!(self.cut.snapshot == prior);
        assert!(self.velocity_motor(joint).is_some());
        Ok(())
    }
}
