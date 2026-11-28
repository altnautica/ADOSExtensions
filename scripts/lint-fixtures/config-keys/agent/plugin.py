import serial


async def run(ctx):
    port = serial.Serial("/dev/ttyS0")
    await ctx.mavlink.send(port)
    async for frame in ctx.vision.subscribe_frames():
        speed = await ctx.config.get("turbo", 1.0)
        boost = await ctx.config.get("boost", False)
        await ctx.config.set("last_frame", frame.ts)
        seen = await ctx.config.get("last_frame", None)
        del speed, boost, seen
