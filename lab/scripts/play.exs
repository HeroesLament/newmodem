# Repeats a recorded piece of a cell from a LibreSDR for a few seconds, to
# test a receiver next to it. For nervezynq firmware that does nothing else.
#
# /data/newmodem holds image.bin, nervezynq's scripts, and ring.bin (`air ring`)
# or frames.bin (`air frames`). Start with
# `Code.eval_file("/data/newmodem/play.exs")`, after
# `Application.put_env(:newmodem, :play_ms, MS)`. With `:play` set to `:frames`
# it is frames.bin that is played.
#
# The limits are fixed here: 2489 MHz, 30 dB of attenuation, 8 s. The
# transmitter is off again afterwards, and the last line says so.

dir = "/data/newmodem/"
ms = min(Application.get_env(:newmodem, :play_ms, 2_000), 8_000)
frequency = 2_489_000_000
# The memory holds 131,072 samples, which is 20 ms at the lower rate.
{file, rate} =
  case Application.get_env(:newmodem, :play, :ring) do
    :ring -> {"ring.bin", 7_680_000}
    :frames -> {"frames.bin", 6_553_600}
  end

attenuation = 30.0
caller = self()

setup = fn ->
  for f <- ~w(silicon_sweep.exs rb_check.exs sdr.exs tx_tone.exs tx_loop.exs), do: Code.compile_file(dir <> f)

  for mod <- [SiliconSweep.Devcfg, SiliconSweep.DmaBuf], Process.whereis(mod) == nil do
    {:ok, _} = mod.start_link()
  end

  {:ok, _} = Nervezynq.PL.reload(dir <> "image.bin")
  sdr = Nervezynq.SDR
  {:ok, _} = sdr.open(frequency: frequency, sample_rate: rate, gain_db: 20)
  {:ok, test} = sdr.selftest()
  IO.inspect(test.pass, label: "receive self-test")
  {:ok, _} = sdr.enable(:rx)
  Nervezynq.TxTone.set_tx_atten(89.75)
end

play = fn ->
  tx = Nervezynq.TxTone
  loop = Nervezynq.TxLoop

  if Nervezynq.SDR.sample_rate() != rate do
    {:ok, _} = Nervezynq.SDR.open(frequency: frequency, sample_rate: rate, gain_db: 20)
    tx.set_tx_atten(89.75)
  end

  IO.inspect(Nervezynq.SDR.status().data_clk_mhz, label: "data clock in MHz, 4 times #{rate}")
  {:ok, lo} = tx.set_tx_lo(frequency)
  true = lo.vco_locked and abs(lo.readback_hz - frequency) < 1_000
  IO.inspect(lo.readback_hz, label: "transmit frequency")
  ring = File.read!(dir <> file)
  1_048_576 = byte_size(ring)
  :ok = loop.dma_write(ring)
  IO.puts("ON THE AIR for #{ms} ms")
  # Waits in this process, then switches off, whatever happens to the session.
  result = loop.dma_key(ms, atten_db: attenuation)
  IO.inspect(result, label: "OFF", limit: :infinity)
  {:ok, _} = Nervezynq.SDR.enable(:rx)
  IO.inspect(%{state: Nervezynq.AD9363.ENSM.state(), attenuation: tx.tx_atten()}, label: "afterwards")
end

work = fn name, fun ->
  send(
    caller,
    {name, self(),
     try do
       fun.()
       :ok
     catch
       kind, reason ->
         if Code.ensure_loaded?(Nervezynq.TxLoop), do: Nervezynq.TxLoop.dma_unkey()
         {:error, Exception.format(kind, reason, __STACKTRACE__)}
     end}
  )
end

# Processes of their own: closing the session would end this one. The one that
# sets up stays, because the helpers are linked to it.
group = Process.group_leader()

run = fn name, fun, stay ->
  pid =
    spawn(fn ->
      Process.group_leader(self(), group)
      if stay, do: Process.register(self(), :newmodem_holder)
      work.(name, fun)
      if stay, do: Process.sleep(:infinity)
    end)

  receive do
    {^name, ^pid, :ok} -> :ok
    {^name, ^pid, {:error, text}} -> IO.puts("FAILED\n" <> text); :error
  after
    90_000 -> IO.puts("still running after 90 s"); :error
  end
end

ready = if Process.whereis(:newmodem_holder), do: :ok, else: run.(:setup, setup, true)
if ready == :ok, do: run.(:play, play, false)
