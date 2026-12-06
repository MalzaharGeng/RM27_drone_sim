"""Freshness contract for nested-camera poses measured and published on one host."""
MAX_SOURCE_AGE_US = 200_000          # simulator exposure time; same as legacy
MAX_PIPELINE_US = 320_000            # camera receipt to the final pose publication
MAX_MAILBOX_US = 120_000             # publication to the controller
MAX_TOTAL_US = 380_000               # independent host end-to-end ceiling


def fresh_nested_pose(*, sim_us, now_us, exposure_us, receipt_us, published_us):
    """Only a recent exposure and a recently completed, bounded solve may guide."""
    if any(type(t) is not int for t in (sim_us,now_us,exposure_us,receipt_us,published_us)):
        return False
    return (0 < exposure_us <= sim_us <= exposure_us+MAX_SOURCE_AGE_US
            and 0 < receipt_us <= published_us <= now_us
            and published_us-receipt_us <= MAX_PIPELINE_US
            and now_us-published_us <= MAX_MAILBOX_US
            and now_us-receipt_us <= MAX_TOTAL_US)
