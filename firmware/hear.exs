# Records pieces of 4 ms at 2489 MHz on a LibreSDR, to measure how far its
# crystal is from that of the radio that transmits. Receives only.
#
# /data/newmodem holds image.bin and nervezynq's scripts. On a board that runs
# LibreFronthaul its radio is borrowed, and gets its settings back.

defmodule Newmodem.Piece do
  # A module, because code outside of one is interpreted, and far too slow.
  @compile {:no_warn_undefined, Nervezynq.HPStream}
  @ring 0x10_0000
  @length 0x4_0000
  @words 4_096

  # The last 256 KB that the FPGA wrote to its ring of 1 MB, which takes 17 ms
  # to fill. They may have a seam; a counter in each sample shows it.
  def last do
    stream = Nervezynq.HPStream
    stream.disable()
    stream.select(:radio)
    stream.clear_flags()
    stream.enable()
    Process.sleep(40)
    stream.disable()
    Process.sleep(1)
    start = stream.wptr_offset() - @length + @ring
    for k <- 0..(div(@length, 4 * @words) - 1), into: <<>>, do: read(stream, rem(start + k * 4 * @words, @ring))
  end

  defp read(stream, from) do
    first = min(@words, div(@ring - from, 4))
    {:ok, a} = stream.ring_read(from, first)
    {:ok, b} = if first < @words, do: stream.ring_read(0, @words - first), else: {:ok, []}
    for w <- a ++ b, into: <<>>, do: <<w::little-32>>
  end
end

dir = "/data/newmodem/"
out = "/tmp/heard/"
frequency = 2_489_000_000
rate = 7_680_000
seconds = Application.get_env(:newmodem, :hear_s, 12)
caller = self()
group = Process.group_leader()
lfh? = Process.whereis(:lfh_rx_holder) != nil

setup = fn ->
  files = if lfh?, do: ~w(hp_stream.exs), else: ~w(silicon_sweep.exs rb_check.exs sdr.exs tx_tone.exs hp_stream.exs)
  for f <- files, do: Code.compile_file(dir <> f)

  unless lfh? do
    for mod <- [SiliconSweep.Devcfg, SiliconSweep.DmaBuf], Process.whereis(mod) == nil, do: {:ok, _} = mod.start_link()
    {:ok, _} = Nervezynq.PL.reload(dir <> "image.bin")
    {:ok, _} = Nervezynq.SDR.open(frequency: frequency, sample_rate: rate, gain_db: 50)
    {:ok, _} = Nervezynq.SDR.enable(:rx)
    Nervezynq.TxTone.set_tx_atten(89.75)
  end

  Nervezynq.HPStream.setup()
end

record = fn ->
  File.rm_rf!(out)
  File.mkdir_p!(out)
  stop = System.monotonic_time(:millisecond) + seconds * 1_000
  IO.puts("LISTENING")

  Enum.reduce_while(Stream.iterate(1, &(&1 + 1)), 0, fn i, _ ->
    File.write!("#{out}#{i}.bin", Newmodem.Piece.last())
    if System.monotonic_time(:millisecond) < stop, do: {:cont, i}, else: {:halt, i}
  end)
  |> IO.inspect(label: "recordings")
end

listen = fn ->
  if lfh? do
    sdr = Nervezynq.SDR
    was = LibreFronthaul.Config.radio()

    LibreFronthaul.Radio.exclusive(fn ->
      try do
        {:ok, _} = sdr.set_sample_rate(rate)
        {:ok, _} = sdr.set_frequency(frequency)
        {:ok, _} = sdr.enable(:rx)
        record.()
      after
        {:ok, _} = sdr.set_sample_rate(was.sample_rate_hz)
        {:ok, _} = sdr.set_frequency(was.frequency_hz)
        {:ok, _} = sdr.enable(:rx)
      end
    end)
  else
    record.()
  end
end

# A process of its own that stays: the helpers are linked to it.
run = fn name, fun, stay ->
  pid =
    spawn(fn ->
      Process.group_leader(self(), group)
      if stay, do: Process.register(self(), :newmodem_hear)

      result =
        try do
          fun.()
          :ok
        catch
          kind, reason -> Exception.format(kind, reason, __STACKTRACE__)
        end

      send(caller, {name, self(), result})
      if stay and result == :ok, do: Process.sleep(:infinity)
    end)

  receive do
    {^name, ^pid, :ok} -> :ok
    {^name, ^pid, text} -> IO.puts("FAILED\n" <> text)
  after
    90_000 -> IO.puts("FAILED: still running after 90 s")
  end
end

ready = if Process.whereis(:newmodem_hear), do: :ok, else: run.(:setup, setup, true)
if ready == :ok, do: run.(:listen, listen, false)
IO.puts("DONE")
