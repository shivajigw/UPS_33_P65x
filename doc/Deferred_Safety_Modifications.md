# Deferred Safety Modifications

## FRAM validation failure handling

Recorded on 30 November 2026 during open-loop PWM bench testing.

Implement this change only after all temporary PWM test changes and fault-protection bypasses from the current bench session have been completely reverted and normal protection has been verified.

The application must not automatically load operational default parameters when FRAM validation fails. Unapproved defaults can change control gains, limits, references, operating modes, or protection thresholds and may damage the system.

Required behavior after implementation:

- Keep the rectifier, inverter, buck-boost stage, DC balancer, and PWM outputs disabled.
- Enter a parameter-invalid configuration lock state and reject all start commands.
- Report the exact FRAM validation failure through the HMI and diagnostic registers.
- Preserve the failed FRAM image for diagnosis; do not overwrite it automatically.
- Permit factory-default restoration only after an explicit HMI command from the operator.
- Alternatively permit a complete approved parameter set to be written through the HMI.
- Validate all parameter ranges, write the complete image, verify readback and CRC, and mark the FRAM image valid only after every operation succeeds.
- Require a controlled restart before enabling normal operation.

Before starting this modification, confirm that `BENCH_DISABLE_ALL_FAULTS` and every other temporary open-loop PWM or protection-bypass change from the bench test have been removed or disabled.
