#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint8_t period;
    int8_t exponent;
    bool disabled;
    bool stationary;
    bool heartbeat;
    bool reject;
    bool bad_readback;
    bool reboot;
    unsigned writes;
} SimDrive;

typedef struct {
    SimDrive x;
    SimDrive z;
    bool armed;
    bool sync_active;
    bool sync_pending;
    bool verified;
} SimSystem;

static bool ready(const SimDrive *d)
{
    return d->disabled &&
           d->stationary &&
           d->heartbeat &&
           d->exponent == -3 &&
           !d->reboot;
}

static bool model_write(SimDrive *d, uint8_t requested)
{
    if (!ready(d))
        return false;

    if (d->period == requested)
        return true;

    d->writes++;

    if (d->reject)
        return false;

    d->period = requested;

    return !d->bad_readback && !d->reboot;
}

static bool model_configure(SimSystem *s, uint8_t requested)
{
    s->verified = false;

    if (requested != 10 &&
        requested != 5 &&
        requested != 2 &&
        requested != 1)
        return false;

    if (s->armed || s->sync_active || s->sync_pending)
        return false;

    if (!ready(&s->x) || !ready(&s->z))
        return false;

    if (!model_write(&s->x, requested))
        return false;

    if (!model_write(&s->z, requested))
        return false;

    s->verified =
        ready(&s->x) &&
        ready(&s->z) &&
        !s->x.bad_readback &&
        !s->z.bad_readback &&
        s->x.period == requested &&
        s->z.period == requested;

    return s->verified;
}

static SimSystem setup(void)
{
    SimDrive d = {
        .period = 10,
        .exponent = -3,
        .disabled = true,
        .stationary = true,
        .heartbeat = true
    };

    return (SimSystem){.x = d, .z = d};
}

int main(void)
{
    SimSystem s;

    s = setup();
    assert(model_configure(&s, 5));
    assert(s.verified && !s.armed);
    assert(s.x.period == 5 && s.z.period == 5);
    puts("PASS: Simulated matching 5 ms configuration");

    s = setup();
    s.z.reject = true;
    assert(!model_configure(&s, 5));
    assert(!s.verified && !s.armed);
    puts("PASS: Partial configuration failure");

    s = setup();
    s.z.bad_readback = true;
    assert(!model_configure(&s, 5));
    assert(!s.verified);
    puts("PASS: Incorrect readback rejected");

    s = setup();
    s.z.heartbeat = false;
    assert(!model_configure(&s, 5));
    assert(s.x.writes == 0 && s.z.writes == 0);
    puts("PASS: Missing heartbeat rejected");

    s = setup();
    s.z.disabled = false;
    assert(!model_configure(&s, 5));
    assert(s.x.writes == 0 && s.z.writes == 0);
    puts("PASS: Enabled drive rejected");

    s = setup();
    s.sync_active = true;
    assert(!model_configure(&s, 5));
    puts("PASS: Active SYNC rejected");

    s = setup();
    s.sync_pending = true;
    assert(!model_configure(&s, 5));
    puts("PASS: Pending SYNC rejected");

    s = setup();
    s.armed = true;
    assert(!model_configure(&s, 5));
    puts("PASS: Armed system rejected");

    s = setup();
    s.z.exponent = -2;
    assert(!model_configure(&s, 5));
    puts("PASS: Incorrect exponent rejected");

    s = setup();
    s.x.period = 5;
    s.z.period = 5;
    assert(model_configure(&s, 5));
    assert(s.x.writes == 0 && s.z.writes == 0);
    puts("PASS: Matching configuration requires no writes");

    s = setup();
    assert(!model_configure(&s, 3));
    puts("PASS: Unsupported period rejected");

    puts("Transaction model: 11/11 passed");
    return 0;
}
