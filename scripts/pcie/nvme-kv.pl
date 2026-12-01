#!/usr/bin/perl
# Copyright (c) 2026 Jiri Kastner
# SPDX-License-Identifier: Apache-2.0
#
# NVMe Key Value command set from a Linux host, through nvme-cli
# io-passthru on the generic char device of a KV namespace (Linux creates
# no block device for one: /dev/ngXnY).
#
#   nvme-kv.pl <dev> put   <key> <file> [must-exist|must-not-exist]
#   nvme-kv.pl <dev> get   <key> [file] [size]   value to file or stdout
#   nvme-kv.pl <dev> del   <key>
#   nvme-kv.pl <dev> exist <key>                 exit 0 when it does
#   nvme-kv.pl <dev> list  [key] [size]
#   nvme-kv.pl <dev> flush
#   nvme-kv.pl fp16-gen <count> <file> [scale]   gaussian fp16 values
#   nvme-kv.pl fp16-cmp <file> <file>            error per 32 value block
#
# <key> is text, or hex with 0x (up to 16 bytes). <dev> is /dev/ngXnY;
# the namespace ID is its Y. Values up to the controller's MDTS (128 KiB
# on the ESPRESSObin). On the int6 namespace put takes fp16 vectors and
# get returns them, quantized: fp16-cmp shows what that cost.
#
# Example (ESPRESSObin NVMe KV: ng0n5 values as given, ng0n6 int6):
#   nvme-kv.pl fp16-gen 65536 k.bin
#   nvme-kv.pl /dev/ng0n6 put layer0.k k.bin
#   nvme-kv.pl /dev/ng0n6 get layer0.k k.out
#   nvme-kv.pl fp16-cmp k.bin k.out

use strict;
use warnings;
use File::Temp qw(tempfile);
use IPC::Open3;
use Symbol qw(gensym);

my %STATUS = (
	0x81 => 'Capacity Exceeded',
	0x85 => 'Invalid Value Size',
	0x86 => 'Invalid Key Size',
	0x87 => 'KV Key Does Not Exist',
	0x88 => 'Unrecovered Error',
	0x89 => 'Key Exists',
);

sub usage
{
	open(my $fh, '<', $0) or die;
	while (<$fh>) {
		last if /^use /;
		print STDERR substr($_, 2) if /^# / && !/Copyright|SPDX/;
	}
	exit 2;
}

sub key_dwords
{
	my ($key) = @_;
	my $k = $key =~ /^0x([0-9a-f]+)$/i ? pack('H*', (length($1) & 1 ? '0' : '') . $1) : $key;

	die "key of 1 to 16 bytes\n" if length($k) == 0 || length($k) > 16;
	my @dw = unpack('V4', $k . ("\0" x (16 - length($k))));
	return (length($k), "--cdw2=$dw[0]", "--cdw3=$dw[1]", "--cdw14=$dw[2]",
		"--cdw15=$dw[3]");
}

# run nvme io-passthru: (exit status, stdout, DW0, stderr)
sub passthru
{
	my ($dev, @args) = @_;
	my ($nsid) = $dev =~ /n(\d+)$/ or die "$dev: not /dev/ngXnY\n";
	my $err = gensym;
	my $pid = open3(my $in, my $out, $err, 'nvme', 'io-passthru', $dev,
			"--namespace-id=$nsid", @args);
	close($in);
	binmode($out);
	local $/;
	my $data = <$out> // '';
	my $msg = <$err> // '';
	waitpid($pid, 0);
	my $rc = $? >> 8;
	my ($dw0) = "$msg\n$data" =~ /result:\s*(?:0x)?([0-9a-f]{1,8})/i;

	if ($rc != 0) {
		my ($sc) = $msg =~ /\(0x([0-9a-f]+)\)/i;
		my $s = defined $sc ? $STATUS{hex($sc) & 0xff} : undef;

		$msg .= "($s)\n" if defined $s;
	}
	return ($rc, $data, defined $dw0 ? hex($dw0) : undef, $msg);
}

sub slurp
{
	my ($f) = @_;
	open(my $fh, '<:raw', $f) or die "$f: $!\n";
	local $/;
	my $d = <$fh>;
	return $d // '';
}

sub h2f
{
	my ($h) = @_;
	my $e = ($h >> 10) & 0x1f;
	my $m = $h & 0x3ff;
	my $v = $e == 0 ? $m * 2**-24 : $e == 31 ? 65504 : ($m | 0x400) * 2**($e - 25);

	return ($h & 0x8000) ? -$v : $v;
}

sub f2h
{
	my ($v) = @_;
	my $s = $v < 0 ? 0x8000 : 0;
	my $a = abs($v);

	return $s if $a < 2**-25;
	return $s | 0x7bff if $a >= 65504;
	my $e = int(log($a) / log(2));
	$e-- if 2**$e > $a;
	$e++ if 2**($e + 1) <= $a;
	if ($e < -14) {
		return $s | int($a / 2**-24 + 0.5);
	}
	my $f = int(($a / 2**$e - 1) * 1024 + 0.5);
	if ($f == 1024) {
		$f = 0;
		$e++;
	}
	return $s | 0x7bff if $e + 15 >= 31;
	return $s | (($e + 15) << 10) | $f;
}

usage() if @ARGV < 1;

if ($ARGV[0] eq 'fp16-gen') {
	my (undef, $n, $file, $scale) = @ARGV;
	usage() unless defined $file;
	$scale //= 1.0;
	open(my $fh, '>:raw', $file) or die "$file: $!\n";
	for (my $i = 0; $i < $n; $i++) {
		# Box-Muller; now and then a block with a larger scale
		my $g = sqrt(-2 * log(1 - rand())) * cos(6.283185307 * rand());
		my $blk = int($i / 32) % 17 == 0 ? 8 : 1;

		print $fh pack('v', f2h($g * $scale * $blk));
	}
	close($fh) or die "$file: $!\n";
	exit 0;
}

if ($ARGV[0] eq 'fp16-cmp') {
	my (undef, $fa, $fb) = @ARGV;
	usage() unless defined $fb;
	my @a = unpack('v*', slurp($fa));
	my @b = unpack('v*', slurp($fb));
	my ($worst, $sum, $sig, $noise, $max_abs) = (0, 0, 0, 0, 0);

	die "$fa: " . @a . " values, $fb: " . @b . "\n" if @a != @b;
	for (my $i = 0; $i < @a; $i += 32) {
		my $end = $i + 32 < @a ? $i + 32 : @a;
		my $max = 0;

		for my $j ($i .. $end - 1) {
			my $x = abs(h2f($a[$j]));
			$max = $x if $x > $max;
		}
		for my $j ($i .. $end - 1) {
			my $d = abs(h2f($a[$j]) - h2f($b[$j]));

			$sum += $d;
			$noise += $d * $d;
			$sig += h2f($a[$j])**2;
			$max_abs = $d if $d > $max_abs;
			$worst = $d / $max if $max > 0 && $d / $max > $worst;
		}
	}
	printf "%d values: mean |err| %.6g, max |err| %.6g, worst %.4f of the block max " .
	       "(int6: 1/62 + fp16 rounding), SNR %.1f dB\n", scalar(@a), $sum / @a, $max_abs, $worst,
	       $noise > 0 ? 10 * log($sig / $noise) / log(10) : 999;
	exit 0;
}

my ($dev, $op, @rest) = @ARGV;
usage() unless defined $op;

if ($op eq 'put') {
	my ($key, $file, $opt) = @rest;
	usage() unless defined $file;
	my ($kl, @kdw) = key_dwords($key);
	my $len = -s $file // die "$file: $!\n";
	my $o = !defined $opt ? 0 : $opt eq 'must-exist' ? 1 << 8 :
		$opt eq 'must-not-exist' ? 1 << 9 : usage();
	my @data = $len > 0 ? ('--write', "--data-len=$len", "--input-file=$file") : ();
	my ($rc, undef, undef, $msg) = passthru($dev, '--opcode=0x01', "--cdw10=$len",
						"--cdw11=" . ($o | $kl), @kdw, @data);
	die $msg if $rc != 0;
	exit 0;
}

if ($op eq 'get') {
	my ($key, $file, $size) = @rest;
	my ($kl, @kdw) = key_dwords($key // usage());
	$size //= 131072;
	my ($rc, $data, $dw0, $msg) = passthru($dev, '--opcode=0x02', '--read', '--raw-binary',
					       "--data-len=$size", "--cdw10=$size", "--cdw11=$kl",
					       @kdw);
	die $msg if $rc != 0;
	if (defined $dw0) {
		warn "value of $dw0 B, buffer $size B: start only\n" if $dw0 > $size;
		$data = substr($data, 0, $dw0 < $size ? $dw0 : $size);
	}
	if (defined $file && $file ne '-') {
		open(my $fh, '>:raw', $file) or die "$file: $!\n";
		print $fh $data;
		close($fh) or die "$file: $!\n";
	} else {
		binmode(STDOUT);
		print $data;
	}
	exit 0;
}

if ($op eq 'del' || $op eq 'exist') {
	my ($kl, @kdw) = key_dwords($rest[0] // usage());
	my ($rc, undef, undef, $msg) = passthru($dev, $op eq 'del' ? '--opcode=0x10' :
						'--opcode=0x14', "--cdw11=$kl", @kdw);
	if ($op eq 'exist') {
		print $rc == 0 ? "yes\n" : "no\n";
		exit($rc == 0 ? 0 : 1);
	}
	die $msg if $rc != 0;
	exit 0;
}

if ($op eq 'list') {
	my ($key, $size) = @rest;
	my ($kl, @kdw) = defined $key ? key_dwords($key) : (0);
	$size //= 65536;
	my ($rc, $data, undef, $msg) = passthru($dev, '--opcode=0x06', '--read', '--raw-binary',
						"--data-len=$size", "--cdw10=$size",
						"--cdw11=$kl", @kdw);
	die $msg if $rc != 0;
	my $n = unpack('V', $data);
	my $pos = 4;
	for (1 .. $n) {
		my $l = unpack('v', substr($data, $pos, 2));
		my $k = substr($data, $pos + 2, $l);

		print $k =~ /^[[:print:]]+$/ ? "$k\n" : '0x' . unpack('H*', $k) . "\n";
		$pos += ($l + 2 + 3) & ~3;
	}
	exit 0;
}

if ($op eq 'flush') {
	my ($rc, undef, undef, $msg) = passthru($dev, '--opcode=0x00');
	die $msg if $rc != 0;
	exit 0;
}

usage();
