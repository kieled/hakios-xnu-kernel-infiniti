/*
 * The audio DSP's bring-up and its link (drivers/board/adsp.c), compiled as it is into a host program, its parts
 * that need no TrustZone and no running DSP called one at a time: against a model of the doorbells (IPCC) and of
 * the shared memory with GLINK's queues and the DSP's items in it, the DSP's side of them played by the test. What
 * is tested: an answer the DSP gives to a request for an intent on one channel is not taken for the answer on
 * another that has its number on our side; an intent of the DSP's told again is known once, at its new size;
 * once the DSP says it has given up, nothing sent to it waits for an intent or an answer of its; what the DSP
 * writes reaches the log only as printable text; and the DSP's QRTR hello on a channel it has closed and opened
 * again is answered, as the first one was.
 *
 *   adsp_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];

/* ---- the made-up SoC's blocks (workbench/devices/phone-video: ipc { }) ---------------------------------------- */

#define IPCC_AT         0x00408000u
#define AOSS_AT         0x0c300000u
#define SMEM_BYTES      0x200000u

/* IPCC: the doorbells recorded, the one at the front named until it is cleared */
static uint32_t pending[16];
static unsigned pending_count;
static uint32_t aoss_regs[0x400 / 4];

static uint8_t *smem_bytes;                     /* the shared memory: the driver reads it as memory and through rd() */

static bool
in_smem(vm_offset_t address)
{
	return smem_bytes != NULL && address >= (vm_offset_t)smem_bytes && address < (vm_offset_t)smem_bytes + SMEM_BYTES;
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	uint32_t value;

	if (in_smem(address)) {
		memcpy(&value, (const void *)address, 4);
		return value;
	}
	if (address == IPCC_AT + 0x10) {                                /* (IPCC_RECEIVED) */
		return pending_count ? pending[0] : 0xffffffffu;
	}
	if (address >= AOSS_AT && address < AOSS_AT + 0x400) {
		return aoss_regs[(address - AOSS_AT) / 4];
	}
	return 0;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	if (in_smem(address)) {
		memcpy((void *)address, &value, 4);
		return;
	}
	if (address == IPCC_AT + 0x1c) {                                /* (IPCC_CLEAR): that one heard, the next named */
		for (unsigned i = 0; i < pending_count; i++) {
			if (pending[i] == value) {
				memmove(&pending[i], &pending[i + 1], (pending_count - i - 1) * sizeof(pending[0]));
				pending_count--;
				break;
			}
		}
	}
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
vm_offset_t ml_io_map_wcomb(vm_offset_t phys, vm_size_t size __unused) { return phys; }
void ml_io_unmap(vm_offset_t address __unused, vm_size_t size __unused) { }

vm_offset_t
ml_io_map_unmappable(vm_offset_t phys __unused, vm_size_t size, unsigned int flags __unused)
{
	return size == SMEM_BYTES ? (vm_offset_t)smem_bytes : 0;
}

uint64_t kvtophys(vm_offset_t va) { return va; }

/* (what adsp.c calls elsewhere: these scenarios reach none of it, or nothing of it that answers) */
struct fake_lock hakios_aop_mailbox_lock = { PTHREAD_MUTEX_INITIALIZER }, hakios_smem_alloc_lock = { PTHREAD_MUTEX_INITIALIZER };
void hakios_rpmh_lock(void) { }
void hakios_rpmh_unlock(void) { }
const uint8_t *hakios_image_file(const char *dir __unused, const char *name __unused, uint64_t *size __unused, int *disk __unused)
{
	return NULL;
}
struct hakios_battery_state;
void hakios_battery_report(const struct hakios_battery_state *state __unused) { }
void hakios_sound_dsp_up(void) { }
void hakios_sound_dsp_down(void) { }
void hakios_sound_quiesce(void) { }
void hakios_sound_quiesce_dsp_off(void) { }
void hakios_mic_dsp_up(void) { }
void hakios_mic_dsp_down(void) { }
/* the sensor hub's two drivers (board/ssc.c, board/fastrpc.c), with sensors=1: not under test here */
struct hakios_qrtr_ops;
void hakios_ssc_dsp_up(const struct hakios_qrtr_ops *transport __unused) { }
void hakios_ssc_dsp_down(void) { }
void hakios_fastrpc_dsp_up(void) { }
void hakios_fastrpc_dsp_down(void) { }
void hakios_fastrpc_quiesce(void) { }
void hakios_fastrpc_input(const uint8_t *data __unused, uint32_t length __unused) { }
void loader_return(void) { }

#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define __offsetof offsetof
#define os_atomic_load(pointer, order)          __atomic_load_n((pointer), __ATOMIC_SEQ_CST)
#define VM_WIMG_IO 2
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#define get adsp_get
#include "board/adsp.c"
#undef get
#undef printf

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)
#define WAIT_FOR(cond, ms) do { for (int waited = 0; !(cond) && waited < (ms); waited += 5) usleep(5000); } while (0)

/* the phone, with the driver's blocks where hakios_adsp_init() and the first steps put them, and no pauses */
static void
phone(void)
{
	board = "phone-video";
	boot_args = "";
	fake_delay_divisor = 5;
	aoss.phys = hakios_board()->ipc.aoss;
	ipcc.phys = hakios_board()->ipc.ipcc;
	need(&aoss);                            /* (as steps 3 and 7 leave them) */
	need(&ipcc);
	pause_ms = 0;
	new_from = ~0u;
	step = 9;
}

/* ---- the shared memory, laid out as a boot loader does (workbench/smem_test.c) ---------------------------- */

#define TABLE           (SMEM_BYTES - 0x1000u)
#define OURS_WITH_ADSP  0x10000u                /* the partition of processors 0 and 2 */
static unsigned partitions;

static void
smem_partition_at(uint32_t offset, uint32_t size, uint16_t one, uint16_t other)
{
	struct smem_table_entry entry = { .offset = offset, .size = size, .host0 = one, .host1 = other, .cacheline = 64 };
	struct smem_partition header = { .magic = { '$', 'P', 'R', 'T' }, .host0 = one, .host1 = other, .size = size,
		                         .free_uncached = sizeof(header), .free_cached = size };
	struct smem_table table;

	memcpy(smem_bytes + TABLE + sizeof(table) + partitions * sizeof(entry), &entry, sizeof(entry));
	memcpy(&table, smem_bytes + TABLE, sizeof(table));
	table.count = ++partitions;
	memcpy(smem_bytes + TABLE, &table, sizeof(table));
	memcpy(smem_bytes + offset, &header, sizeof(header));
}

/* an item of the partition of us and the DSP, `length` bytes, from the bottom; where its bytes are */
static uint32_t
smem_item_made(uint16_t item, const void *data, uint32_t length)
{
	struct smem_partition header;
	uint32_t padded = (length + 7) & ~7u;
	struct smem_entry entry = { .canary = SMEM_CANARY, .item = item, .size = padded, .padding_data = (uint16_t)(padded - length) };
	uint32_t where;

	memcpy(&header, smem_bytes + OURS_WITH_ADSP, sizeof(header));
	where = OURS_WITH_ADSP + header.free_uncached + sizeof(entry);
	memcpy(smem_bytes + OURS_WITH_ADSP + header.free_uncached, &entry, sizeof(entry));
	if (data != NULL) {
		memcpy(smem_bytes + where, data, length);
	}
	header.free_uncached += sizeof(entry) + padded;
	memcpy(smem_bytes + OURS_WITH_ADSP, &header, sizeof(header));
	return where;
}

static void
shared_memory(void)
{
	struct smem_table table = { .magic = { '$', 'T', 'O', 'C' }, .version = 1 };

	smem_bytes = aligned_alloc(4096, SMEM_BYTES);
	memset(smem_bytes, 0, SMEM_BYTES);
	memcpy(smem_bytes + TABLE, &table, sizeof(table));
	smem_partition_at(OURS_WITH_ADSP, 0x40000, SMEM_US, SMEM_ADSP);
}

/* GLINK's descriptor and two queues of 16K, found by the driver as step 8 finds them */
#define QUEUE_BYTES     0x4000u
static uint32_t descriptor_at, ours_at, theirs_at, ours_read;

static uint32_t
smem_u32(uint32_t offset)
{
	uint32_t value;

	memcpy(&value, smem_bytes + offset, 4);
	return value;
}

static void
smem_set_u32(uint32_t offset, uint32_t value)
{
	memcpy(smem_bytes + offset, &value, 4);
}

static void
glink_queues(void)
{
	descriptor_at = smem_item_made(ITEM_GLINK_DESCRIPTOR, NULL, 32);
	ours_at = smem_item_made(ITEM_GLINK_OUR_QUEUE, NULL, QUEUE_BYTES);
	theirs_at = smem_item_made(ITEM_GLINK_THEIR_QUEUE, NULL, QUEUE_BYTES);
	CHECK(glink_find(), "the driver finds GLINK's items");
	ours_read = 0;
}

/* a message of the DSP's into its queue, padded to eight, and its head moved (under the link's lock: a sender pumps) */
static void
dsp_says(uint16_t command, uint16_t param1, uint32_t param2, const void *more, uint32_t more_length)
{
	struct glink_message message = { command, param1, param2 };
	uint32_t head;

	lck_mtx_lock(&glink_lock);
	head = smem_u32(descriptor_at + GLINK_THEIR_HEAD);
	head += glink_queue_put(smem_bytes + theirs_at, QUEUE_BYTES, head, &message, sizeof(message), more, more_length);
	smem_set_u32(descriptor_at + GLINK_THEIR_HEAD, head % QUEUE_BYTES);
	lck_mtx_unlock(&glink_lock);
}

static void
dsp_opens(uint16_t channel, const char *name, uint32_t name_length)
{
	char padded[64] = { 0 };

	memcpy(padded, name, name_length);
	dsp_says(GLINK_OPEN, channel, name_length, padded, (name_length + 7) & ~7u);
}

/* a whole packet of the DSP's on its channel into our intent */
static void
dsp_sends(uint16_t channel, uint32_t intent, const void *data, uint32_t length)
{
	uint8_t more[512] = { 0 };
	uint32_t words[2] = { length, 0 };

	memcpy(more, words, sizeof(words));
	memcpy(more + 8, data, length);
	dsp_says(GLINK_DATA, channel, intent, more, 8 + length);
}

/* what the driver makes of it all */
static void
pump(void)
{
	lck_mtx_lock(&glink_lock);
	glink_pump();
	lck_mtx_unlock(&glink_lock);
}

/* our messages the DSP has not read yet, read now: how many of each command, and the last of each */
static struct glink_message last_of[16];

static uint8_t last_data[sizeof(struct gpr_header) + GPR_MAX_PAYLOAD + 64];
static uint32_t last_data_len;

static void
dsp_reads(unsigned counts[16])
{
	uint32_t head;

	memset(counts, 0, 16 * sizeof(counts[0]));
	lck_mtx_lock(&glink_lock);
	head = smem_u32(descriptor_at + GLINK_OUR_HEAD);
	while (ours_read != head) {
		struct glink_message message;
		uint32_t words[2] = { 0, 0 };

		glink_queue_peek(smem_bytes + ours_at, QUEUE_BYTES, ours_read, 0, &message, sizeof(message));
		if (message.command == GLINK_DATA) {
			glink_queue_peek(smem_bytes + ours_at, QUEUE_BYTES, ours_read, 8, words, sizeof(words));
			last_data_len = words[0] < sizeof(last_data) ? words[0] : (uint32_t)sizeof(last_data);
			if (last_data_len != 0) {
				glink_queue_peek(smem_bytes + ours_at, QUEUE_BYTES, ours_read, 16, last_data, last_data_len);
			}
		}
		counts[message.command & 15]++;
		last_of[message.command & 15] = message;
		ours_read = glink_queue_after(ours_read, (uint32_t)glink_message_length(&message, words[0]), QUEUE_BYTES);
	}
	smem_set_u32(descriptor_at + GLINK_OUR_TAIL, ours_read);
	lck_mtx_unlock(&glink_lock);
}

/* the link as step 9 takes it up, without its thread */
static void
link_taken_up(void)
{
	glink.features = GLINK_INTENT_REUSE;
	glink.up = true;
}

/* a channel of ours opened both ways: the DSP's open (as its number `theirs') and its acknowledgement of ours */
static void
channel_opened(unsigned c, uint16_t theirs)
{
	unsigned counts[16];

	dsp_opens(theirs, glink.channel[c].name, (uint32_t)strlen(glink.channel[c].name) + 1);
	pump();
	dsp_says(GLINK_OPEN_ACK, (uint16_t)glink.channel[c].ours, 0, NULL, 0);
	pump();
	dsp_reads(counts);
	CHECK(glink.channel[c].open, "\"%s\" is open", glink.channel[c].name);
}

/* nothing in the log a terminal would take for anything but text */
static bool
log_printable(void)
{
	for (const char *c = log_text; *c != 0; c++) {
		if (*c != '\n' && (*c < 0x20 || *c > 0x7e)) {
			return false;
		}
	}
	return true;
}

/* ---- scenarios -------------------------------------------------------------------------------------- */

/* a message sent on a channel on a thread of its own, as the sound's and the battery's threads send */
static struct {
	struct glink_channel *channel;
	uint32_t length;
	int error;
	volatile bool done;
	uint64_t took_ms;
} sending;

static void *
send_thread(void *parameter __unused)
{
	static uint8_t data[0x800];
	uint64_t began = mach_absolute_time();

	sending.error = glink_send(sending.channel, data, sending.length);
	sending.took_ms = (mach_absolute_time() - began) / 1000000;
	__atomic_store_n(&sending.done, true, __ATOMIC_RELEASE);
	return NULL;
}

static pthread_t
send_begun(unsigned c, uint32_t length)
{
	pthread_t thread;

	sending.channel = &glink.channel[c];
	sending.length = length;
	sending.done = false;
	pthread_create(&thread, NULL, send_thread, NULL);
	return thread;
}

/*
 * Each side names a channel by its own number, and the DSP answers our request for an intent with its own (Linux's
 * qcom_glink_handle_intent_req_ack() looks the number up among the remote's): the DSP's "PMIC_RTR_ADSP_APPS" is its
 * channel 1, our "IPCRTR" ours 1. Its refusal of an intent on its channel 1 is not the answer to the request
 * "IPCRTR" waits on: that send goes on waiting, and goes out once the DSP grants it its intent.
 */
static void
intent_answer_own_channel(void)
{
	unsigned counts[16] = { 0 };
	uint32_t intent[2] = { 0x800, 9 };
	pthread_t thread;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	channel_opened(CHANNEL_PMIC, 1);
	channel_opened(CHANNEL_QRTR, 7);
	CHECK(glink.channel[CHANNEL_QRTR].ours == 1 && glink.channel[CHANNEL_PMIC].theirs == 1, "the numbers as said");

	thread = send_begun(CHANNEL_QRTR, 0x100);
	for (unsigned waited = 0; counts[GLINK_INTENT_REQUEST] == 0 && waited < 2000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	CHECK(counts[GLINK_INTENT_REQUEST] == 1 && last_of[GLINK_INTENT_REQUEST].param1 == 1, "IPCRTR asks for an intent");
	dsp_says(GLINK_INTENT_REQUEST_ACK, 1, 0, NULL, 0);                     /* (the DSP's channel 1: the PMIC's) */
	usleep(100000);
	CHECK(!__atomic_load_n(&sending.done, __ATOMIC_ACQUIRE), "the send on IPCRTR goes on waiting: it returned %d",
	    sending.error);
	dsp_says(GLINK_INTENT_REQUEST_ACK, 7, 1, NULL, 0);                     /* (its channel 7: IPCRTR) */
	dsp_says(GLINK_INTENT, 7, 1, intent, sizeof(intent));
	pthread_join(thread, NULL);
	CHECK(sending.error == 0, "and goes out into the intent granted: %d", sending.error);
	dsp_reads(counts);
	CHECK(counts[GLINK_DATA] == 1 && last_of[GLINK_DATA].param2 == 9, "%u data, into intent %u", counts[GLINK_DATA],
	    last_of[GLINK_DATA].param2);
}

/*
 * The DSP says it has given up while the link runs: a message to it then fails at once, instead of waiting five
 * seconds for an intent a dead DSP never gives, and a question over APR is not waited on for an answer that never
 * comes; the link is taken down, its thread ending.
 */
static void
dsp_gives_up(void)
{
	struct smp2p item = { .magic = SMP2P_MAGIC, .version = 1, .local = SMEM_ADSP, .remote = SMEM_US, .total = 16, .valid = 1 };
	uint32_t intent[2] = { 0x200, 3 }, item_at;
	uint64_t began;
	thread_t thread;
	pthread_t sender;
	bool answered;

	phone();
	shared_memory();
	memcpy(item.entry[0].name, "slave-kernel", 12);
	item.entry[0].value = DSP_READY;
	item_at = smem_item_made(ITEM_SMP2P_THEIRS, &item, sizeof(item));
	glink_queues();
	link_taken_up();
	channel_opened(CHANNEL_APR, 4);
	channel_opened(CHANNEL_QRTR, 5);
	dsp_says(GLINK_INTENT, 4, 1, intent, sizeof(intent));                  /* (one intent for APR, none for IPCRTR) */
	pump();
	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &thread) == KERN_SUCCESS, "the link's thread");
	usleep(100000);                         /* (the thread has read the item as it was) */
	smem_set_u32(item_at + SMP2P_AT_VALUE(0), DSP_READY | DSP_FATAL);
	WAIT_FOR(logged("THE AUDIO DSP SAYS IT HAS GIVEN UP"), 2000);
	CHECK(logged("THE AUDIO DSP SAYS IT HAS GIVEN UP"), "the link's thread sees it: %s", log_text);

	sender = send_begun(CHANNEL_QRTR, 0x40);
	pthread_join(sender, NULL);
	CHECK(sending.error == ENOTCONN, "a message to a DSP that has given up is not sent: %d", sending.error);
	CHECK(sending.took_ms < 300, "and not waited for: %llu ms", (unsigned long long)sending.took_ms);

	began = mach_absolute_time();
	answered = hakios_adsp_apr(APR_SVC_ADSP_CORE, 0, 0, AVCS_CMD_ADSP_EVENT_GET_STATE, NULL, 0, 5000, NULL);
	CHECK(!answered && mach_absolute_time() - began < 300000000ull, "a question over APR is not waited on: %llu ms",
	    (unsigned long long)(mach_absolute_time() - began) / 1000000);
	link_stop();
	CHECK(!link_runs && !glink.up, "the link is down, its thread ended");
}

/* what the DSP writes -- its last words, its entries' names, the channels it opens -- reaches the log as text */
static void
dsp_text_filtered(void)
{
	static const char words[] = "fatal\x1b[2J\r\nerr:\x07";
	static const char channel[] = "\x1b[31mDIAG\x07";
	struct smp2p item = { .magic = SMP2P_MAGIC, .version = 1, .local = SMEM_ADSP, .remote = SMEM_US, .total = 16, .valid = 2 };

	phone();
	shared_memory();
	smem_item_made(ITEM_CRASH_REASON, words, sizeof(words));
	show_crash_reason();
	CHECK(logged("\"fatal?[2J??err:?\""), "the last words, every byte that is not text a '?': %s", log_text);

	memcpy(item.entry[0].name, "slave-kernel", 12);
	memcpy(item.entry[1].name, "\x1b]0;owned\x07\x1b[Kabc", 16);    /* (no zero: sixteen bytes of name) */
	show_words("the DSP's item", &item);
	CHECK(logged("slave-kernel = 0;") && logged(" ?]0;owned??[Kabc = 0;"), "the entries' names: %s", log_text);

	glink_queues();
	dsp_opens(9, channel, sizeof(channel));
	CHECK(step_queues(), "step 8 reads the DSP's queue");
	CHECK(logged("open 9 0xb ?[31mDIAG?"), "a channel's name in the DSP's queue: %s", log_text);
	link_taken_up();
	pump();
	CHECK(logged("the DSP opens \"?[31mDIAG?\" as its channel 9: left unanswered"), "a channel nobody here speaks: %s", log_text);
	CHECK(log_printable(), "nothing but text in the log");
}

/* the DSP's QRTR hello, from its node's control port to ours, on its channel `theirs' into our first intent */
static void
dsp_hello(uint16_t theirs)
{
	struct {
		struct qrtr_header header;
		struct qrtr_control control;
	} hello = { { 1, QRTR_HELLO, 5, QRTR_CONTROL, 0, sizeof(struct qrtr_control), QRTR_US, QRTR_CONTROL }, { QRTR_HELLO } };

	dsp_sends(theirs, 1, &hello, sizeof(hello));
}

/*
 * The DSP closes "IPCRTR" and opens it again -- the driver takes it up afresh, our open and our intents again --
 * and its router, on a channel new to it, says hello again, as it did on the first: that hello is answered as the
 * first was. Left unanswered, the DSP's router never takes us for a node that is there, and tells nothing more.
 */
static void
qrtr_hello_again(void)
{
	uint32_t intent[2] = { 0x800, 9 };
	unsigned counts[16] = { 0 }, answered = 0;
	thread_t thread;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &thread) == KERN_SUCCESS, "the link's thread");
	for (uint16_t session = 0; session < 2; session++) {
		uint16_t theirs = (uint16_t)(5 + session);

		channel_opened(CHANNEL_QRTR, theirs);
		dsp_says(GLINK_INTENT, theirs, 1, intent, sizeof(intent));
		dsp_hello(theirs);
		for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 2000; waited += 5) {
			usleep(5000);
			dsp_reads(counts);
		}
		CHECK(counts[GLINK_DATA] == 1, "session %u: the DSP's hello answered: %u data", session, counts[GLINK_DATA]);
		answered += counts[GLINK_DATA];
		counts[GLINK_DATA] = 0;
		dsp_says(GLINK_CLOSE, theirs, 0, NULL, 0);
		WAIT_FOR(!glink.channel[CHANNEL_QRTR].open, 1000);
		dsp_reads(counts);
		CHECK(counts[GLINK_CLOSE] == 1, "session %u: closed from our side too", session);
		dsp_says(GLINK_CLOSE_ACK, (uint16_t)glink.channel[CHANNEL_QRTR].ours, 0, NULL, 0);
	}
	CHECK(answered == 2, "both hellos answered: %u", answered);
	CHECK(qrtr_hellos == 2, "two hellos heard: %u", qrtr_hellos);
	link_stop();
	CHECK(!link_runs, "the link's thread ended");
}

/*
 * The DSP tells of an intent of its again, under the number of one we know (its size now another): the one we
 * know is that intent, told anew, not a second beside it -- even when a place before it is free, the DSP having
 * taken back another intent. Kept twice, the old size stays, and a message too long for the intent as it is now
 * goes into it: the DSP drops it.
 */
static void
intent_told_again(void)
{
	uint32_t two[4] = { 0x100, 5, 0x1000, 6 }, again[2] = { 0x80, 6 };
	unsigned counts[16] = { 0 }, known = 0;
	pthread_t thread;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	channel_opened(CHANNEL_APR, 4);
	dsp_says(GLINK_INTENT, 4, 2, two, sizeof(two));
	dsp_says(GLINK_DONE, 4, 5, NULL, 0);                                   /* (its intent 5 taken back) */
	dsp_says(GLINK_INTENT, 4, 1, again, sizeof(again));                    /* (its intent 6, of 0x80 bytes now) */
	pump();
	for (unsigned n = 0; n < sizeof(glink.channel[CHANNEL_APR].their_intents) / sizeof(glink.channel[CHANNEL_APR].their_intents[0]);
	    n++) {
		known += glink.channel[CHANNEL_APR].their_intents[n].there;
	}
	CHECK(known == 1, "one intent of the DSP's known: %u", known);

	thread = send_begun(CHANNEL_APR, 0x200);
	for (unsigned waited = 0; counts[GLINK_INTENT_REQUEST] == 0 && counts[GLINK_DATA] == 0 && waited < 2000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	CHECK(counts[GLINK_DATA] == 0, "nothing sent into intent %u, of 0x80 bytes now", last_of[GLINK_DATA].param2);
	CHECK(counts[GLINK_INTENT_REQUEST] == 1, "an intent asked for instead");
	dsp_says(GLINK_INTENT_REQUEST_ACK, 4, 0, NULL, 0);
	pthread_join(thread, NULL);
	CHECK(sending.error == ENOBUFS, "and not sent when the DSP refuses it: %d", sending.error);
}

/*
 * AudioReach GPR on "adsp_apps": step 11 with adsp_no_apr polls APM_CMD_GET_SPF_STATE with the
 * exact 24-byte GPR header (dest_domain 2 = ADSP, src_domain 3 = APPS, src_port 3, dest_port 1),
 * receives APM_CMD_RSP_GET_SPF_STATE (status 1), marks GPR ready, routes unsolicited events to
 * hakios_adsp_gpr_events(), and handles >256-byte heap-allocated GPR payloads cleanly.
 */
static volatile uint32_t gpr_event_count, gpr_event_opcode, gpr_event_token, gpr_event_word0;
static volatile bool gpr_event_try_sync, gpr_event_sync_rejected;

static bool
test_gpr_event(uint32_t src_port, uint32_t dest_port, uint32_t opcode, uint32_t token, const uint32_t *payload, uint32_t length)
{
	if (gpr_event_try_sync) {
		gpr_event_try_sync = false;
		/* Synchronous GPR call from the link thread must be refused immediately without deadlocking. */
		gpr_event_sync_rejected = !hakios_adsp_gpr(GPR_PORT_APM_CLIENT, APM_MODULE_INSTANCE_ID, 0x77,
		    APM_CMD_GET_SPF_STATE, NULL, 0, 200, NULL);
	}
	if (src_port == 0x4001 && dest_port == 0x2001 && opcode == 0x02001004u && length >= 4) {
		gpr_event_opcode = opcode;
		gpr_event_token = token;
		gpr_event_word0 = payload[0];
		__atomic_add_fetch(&gpr_event_count, 1, __ATOMIC_RELEASE);
		return true;
	}
	return false;
}

static void *
gpr_step11_thread(void *parameter)
{
	bool *ok = parameter;

	*ok = step_apr();
	return NULL;
}

struct gpr_call_req {
	uint32_t src_port, dest_port, token, opcode, wait_ms;
	bool ok;
	struct hakios_gpr_answer ans;
};

static void *
gpr_sync_caller(void *parameter)
{
	struct gpr_call_req *r = parameter;

	r->ok = hakios_adsp_gpr(r->src_port, r->dest_port, r->token, r->opcode, NULL, 0, r->wait_ms, &r->ans);
	return NULL;
}

static void
gpr_spf_and_events(void)
{
	uint32_t intents[4] = { 0x400, 1, 0x1400, 2 };
	unsigned counts[16] = { 0 };
	struct gpr_header req = { 0 };
	struct apm_cmd_header apm_hdr = { 0 };
	struct {
		struct gpr_header hdr;
		uint32_t state;
	} rsp;
	struct {
		struct gpr_header hdr;
		uint32_t status;
	} evt;
	uint8_t big_payload[GPR_MAX_PAYLOAD + 1];
	bool step_ok = false;
	thread_t lthread;
	pthread_t asker;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	gpr_reset_state();
	adsp_no_apr = true;
	step = 11;
	channel_opened(CHANNEL_GPR, 6);
	CHECK(glink.channel[CHANNEL_GPR].our_intent_count == 32, "32 GPR intents offered: %u",
	    glink.channel[CHANNEL_GPR].our_intent_count);
	dsp_says(GLINK_INTENT, 6, 2, intents, sizeof(intents));
	pump();
	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &lthread) == KERN_SUCCESS, "link thread");
	thread_deallocate(lthread);

	CHECK(pthread_create(&asker, NULL, gpr_step11_thread, &step_ok) == 0, "step11 thread");
	for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 2000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	CHECK(counts[GLINK_DATA] == 1 && last_data_len == sizeof(struct gpr_header) + sizeof(struct apm_cmd_header),
	    "sent 40-byte AudioReach APM_CMD_GET_SPF_STATE (%u)", last_data_len);
	memcpy(&req, last_data, sizeof(req));
	memcpy(&apm_hdr, last_data + sizeof(req), sizeof(apm_hdr));
	CHECK(req.field == GPR_HDR_FIELD(40u), "GPR header field %#x", req.field);
	CHECK(req.dest_domain == GPR_DOMAIN_ADSP && req.src_domain == GPR_DOMAIN_APPS, "domains %u/%u",
	    req.dest_domain, req.src_domain);
	CHECK(req.src_port == GPR_PORT_APM_CLIENT && req.dest_port == APM_MODULE_INSTANCE_ID && req.opcode == APM_CMD_GET_SPF_STATE,
	    "ports/opcode %#x/%#x/%#x", req.src_port, req.dest_port, req.opcode);
	CHECK(apm_hdr.payload_address_lsw == 0 && apm_hdr.payload_address_msw == 0 &&
	    apm_hdr.mem_map_handle == 0 && apm_hdr.payload_size == 0, "zeroed 16-byte apm_cmd_header");
	dsp_says(GLINK_DONE_REUSE, 6, last_of[GLINK_DATA].param2, NULL, 0);

	memset(&rsp, 0, sizeof(rsp));
	rsp.hdr.field = GPR_HDR_FIELD(sizeof(rsp));
	rsp.hdr.dest_domain = GPR_DOMAIN_APPS;
	rsp.hdr.src_domain = GPR_DOMAIN_ADSP;
	rsp.hdr.src_port = APM_MODULE_INSTANCE_ID;
	rsp.hdr.dest_port = GPR_PORT_APM_CLIENT;
	rsp.hdr.token = req.token;
	rsp.hdr.opcode = APM_CMD_RSP_GET_SPF_STATE;
	rsp.state = 1;
	dsp_sends(6, 1, &rsp, sizeof(rsp));
	pthread_join(asker, NULL);
	CHECK(step_ok && audio_up && hakios_adsp_gpr_ready(), "SPF ready via GPR");

	/* Async GPR event dispatch + link-thread synchronous call rejection */
	gpr_event_count = 0;
	gpr_event_try_sync = true;
	gpr_event_sync_rejected = false;
	hakios_adsp_gpr_events(test_gpr_event);
	memset(&evt, 0, sizeof(evt));
	evt.hdr.field = GPR_HDR_FIELD(sizeof(evt));
	evt.hdr.dest_domain = GPR_DOMAIN_APPS;
	evt.hdr.src_domain = GPR_DOMAIN_ADSP;
	evt.hdr.src_port = 0x4001;
	evt.hdr.dest_port = 0x2001;
	evt.hdr.token = 0x80000003u;
	evt.hdr.opcode = 0x02001004u;
	evt.status = 0x55aa;
	dsp_sends(6, 2, &evt, sizeof(evt));
	WAIT_FOR(__atomic_load_n(&gpr_event_count, __ATOMIC_ACQUIRE) == 1, 1000);
	CHECK(gpr_event_count == 1 && gpr_event_token == 0x80000003u && gpr_event_word0 == 0x55aa, "GPR async event");
	CHECK(gpr_event_sync_rejected, "sync GPR call from link thread refused");
	hakios_adsp_gpr_events(NULL);

	/* Payload boundary checks: 4096 accepted, 4097 rejected */
	memset(big_payload, 0xa5, sizeof(big_payload));
	CHECK(!hakios_adsp_gpr(GPR_PORT_APM_CLIENT, APM_MODULE_INSTANCE_ID, 0x41, 0x01001000u, big_payload,
	    GPR_MAX_PAYLOAD + 1, 0, NULL), "4097-byte GPR payload rejected");
	CHECK(hakios_adsp_gpr(GPR_PORT_APM_CLIENT, APM_MODULE_INSTANCE_ID, 0x42, 0x01001000u, big_payload,
	    GPR_MAX_PAYLOAD, 0, NULL), "4096-byte GPR payload sent");
	dsp_reads(counts);
	CHECK(counts[GLINK_DATA] == 1 && last_data_len == sizeof(struct gpr_header) + GPR_MAX_PAYLOAD, "4096-byte GPR length %u",
	    last_data_len);
	memcpy(&req, last_data, sizeof(req));
	CHECK(GPR_HDR_PKT_SIZE(req.field) == sizeof(struct gpr_header) + GPR_MAX_PAYLOAD &&
	    last_data[sizeof(req) + GPR_MAX_PAYLOAD - 1] == 0xa5, "large GPR header & payload");
	CHECK(GPR_HDR_PKT_SIZE(GPR_HDR_FIELD(0x123456u)) == 0x123456u, "24-bit pkt_size macro");

	/* Oversized (>256 byte) response reports wire length and capped copied length separately */
	{
		struct gpr_call_req call = { .src_port = 0x2002, .dest_port = 0x4002, .token = 0x55, .opcode = 0x01001007u, .wait_ms = 500 };
		uint8_t big_rsp[sizeof(struct gpr_header) + 300];
		struct gpr_header *rh = (struct gpr_header *)big_rsp;

		dsp_says(GLINK_DONE_REUSE, 6, last_of[GLINK_DATA].param2, NULL, 0);
		counts[GLINK_DATA] = 0;
		CHECK(pthread_create(&asker, NULL, gpr_sync_caller, &call) == 0, "oversized rsp caller");
		for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 1000; waited += 5) {
			usleep(5000);
			dsp_reads(counts);
		}
		CHECK(counts[GLINK_DATA] == 1, "oversized rsp cmd sent");
		memset(big_rsp, 0x33, sizeof(big_rsp));
		memset(rh, 0, sizeof(*rh));
		rh->field = GPR_HDR_FIELD(sizeof(big_rsp));
		rh->dest_domain = GPR_DOMAIN_APPS;
		rh->src_domain = GPR_DOMAIN_ADSP;
		rh->src_port = 0x4002;
		rh->dest_port = 0x2002;
		rh->token = 0x55;
		rh->opcode = 0x02001000u;
		dsp_sends(6, 3, big_rsp, sizeof(big_rsp));
		pthread_join(asker, NULL);
		CHECK(call.ok && call.ans.length == 300 && call.ans.copied == HAKIOS_GPR_ANSWER_BYTES &&
		    call.ans.words[0] == 0x33333333u && call.ans.words[63] == 0x33333333u,
		    "oversized rsp wire=%u copied=%u", call.ans.length, call.ans.copied);
	}

	link_stop();
	CHECK(!hakios_adsp_gpr_ready() && !link_runs, "GPR down after link_stop");
}

/*
 * Malformed packets (truncated pkt_size > received length, bad version), mismatched endpoints,
 * and late responses arriving after a request timed out must never satisfy or corrupt the next
 * synchronous GPR request.
 */
static void
gpr_malformed_and_races(void)
{
	uint32_t intents[4] = { 0x400, 1, 0x800, 2 };
	unsigned counts[16] = { 0 };
	struct gpr_call_req call_a = { .src_port = 0x2010, .dest_port = 0x4010, .token = 0x101, .opcode = 0x01001021u, .wait_ms = 40 };
	struct gpr_call_req call_b = { .src_port = 0x2010, .dest_port = 0x4010, .token = 0x102, .opcode = 0x01001021u, .wait_ms = 500 };
	struct {
		struct gpr_header hdr;
		uint32_t word;
	} pkt;
	thread_t lthread;
	pthread_t t;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	gpr_reset_state();
	adsp_no_apr = true;
	channel_opened(CHANNEL_GPR, 6);
	dsp_says(GLINK_INTENT, 6, 2, intents, sizeof(intents));
	pump();
	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &lthread) == KERN_SUCCESS, "link thread");
	thread_deallocate(lthread);

	/* 1. Request A times out */
	CHECK(pthread_create(&t, NULL, gpr_sync_caller, &call_a) == 0, "call A");
	for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 1000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	dsp_says(GLINK_DONE_REUSE, 6, last_of[GLINK_DATA].param2, NULL, 0);
	pthread_join(t, NULL);
	CHECK(!call_a.ok, "request A timed out");

	/* 2. Start Request B, then send: (a) truncated pkt_size > len, (b) wrong src_port with B's token,
	 *    (c) late response for A, and finally (d) genuine response for B. Only (d) may satisfy B. */
	counts[GLINK_DATA] = 0;
	CHECK(pthread_create(&t, NULL, gpr_sync_caller, &call_b) == 0, "call B");
	for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 1000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	dsp_says(GLINK_DONE_REUSE, 6, last_of[GLINK_DATA].param2, NULL, 0);

	/* (a) Truncated packet claiming 64 bytes when only 28 arrive */
	memset(&pkt, 0, sizeof(pkt));
	pkt.hdr.field = GPR_HDR_FIELD(64u);
	pkt.hdr.dest_domain = GPR_DOMAIN_APPS;
	pkt.hdr.src_domain = GPR_DOMAIN_ADSP;
	pkt.hdr.src_port = 0x4010;
	pkt.hdr.dest_port = 0x2010;
	pkt.hdr.token = 0x102;
	pkt.hdr.opcode = APM_CMD_RSP_GET_SPF_STATE;
	pkt.word = 0xbad1;
	dsp_sends(6, 1, &pkt, sizeof(pkt));

	/* (b) Wrong source port carrying B's token */
	pkt.hdr.field = GPR_HDR_FIELD(sizeof(pkt));
	pkt.hdr.src_port = 0x9999;
	pkt.word = 0xbad2;
	dsp_sends(6, 2, &pkt, sizeof(pkt));

	/* (c) Late response for timed-out request A */
	pkt.hdr.src_port = 0x4010;
	pkt.hdr.token = 0x101;
	pkt.word = 0xbad3;
	dsp_sends(6, 3, &pkt, sizeof(pkt));

	/* (d) Real response for B */
	pkt.hdr.token = 0x102;
	pkt.word = 0x600d;
	dsp_sends(6, 4, &pkt, sizeof(pkt));

	pthread_join(t, NULL);
	CHECK(call_b.ok && call_b.ans.token == 0x102 && call_b.ans.words[0] == 0x600d,
	    "only genuine response matched B (ok=%d tok=%#x word=%#x)", call_b.ok, call_b.ans.token, call_b.ans.words[0]);

	link_stop();
}

/*
 * Closing and reopening "adsp_apps" must invalidate GPR readiness immediately, abort any
 * in-flight synchronous caller, and keep hakios_adsp_gpr_ready() false on the new opening
 * until SPF confirms readiness again.
 */
static void
gpr_close_reopen_invalidates(void)
{
	uint32_t intents[4] = { 0x400, 1, 0x800, 2 };
	unsigned counts[16] = { 0 };
	struct gpr_call_req call = { .src_port = 0x2020, .dest_port = 0x4020, .token = 0x201, .opcode = 0x01001021u, .wait_ms = 2000 };
	thread_t lthread;
	pthread_t t;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	gpr_reset_state();
	adsp_no_apr = true;
	channel_opened(CHANNEL_GPR, 6);
	dsp_says(GLINK_INTENT, 6, 2, intents, sizeof(intents));
	pump();
	/* Mark ready on opening 1 */
	lck_mtx_lock(&gpr_wait_lock);
	gpr_up = true;
	gpr_ready_opening = glink.channel[CHANNEL_GPR].openings;
	lck_mtx_unlock(&gpr_wait_lock);
	CHECK(hakios_adsp_gpr_ready(), "GPR ready on opening 1");

	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &lthread) == KERN_SUCCESS, "link thread");
	thread_deallocate(lthread);

	CHECK(pthread_create(&t, NULL, gpr_sync_caller, &call) == 0, "in-flight caller");
	for (unsigned waited = 0; counts[GLINK_DATA] == 0 && waited < 1000; waited += 5) {
		usleep(5000);
		dsp_reads(counts);
	}
	/* DSP closes adsp_apps while caller is waiting */
	dsp_says(GLINK_CLOSE, 6, 0, NULL, 0);
	pthread_join(t, NULL);
	CHECK(!call.ok, "in-flight GPR request aborted on channel close");
	CHECK(!hakios_adsp_gpr_ready(), "GPR not ready after close");

	/* DSP reopens adsp_apps (opening 2): must remain NOT ready until fresh SPF confirmation */
	dsp_says(GLINK_OPEN, 7, 10, "adsp_apps", 10);
	WAIT_FOR(glink.channel[CHANNEL_GPR].asked, 1000);
	dsp_says(GLINK_OPEN_ACK, glink.channel[CHANNEL_GPR].ours, 0, NULL, 0);
	WAIT_FOR(glink_channel_alive(&glink.channel[CHANNEL_GPR]), 1000);
	CHECK(glink.channel[CHANNEL_GPR].openings == 2, "second opening %u", glink.channel[CHANNEL_GPR].openings);
	CHECK(!hakios_adsp_gpr_ready(), "reopened channel stays unready until SPF confirmed");

	link_stop();
}

/*
 * Remote intent table capacity (65, 256, 257 intents):
 * - 65th and 256th intents are stored cleanly.
 * - Duplicate advertisement of an in-use intent preserves in_use=true (never double-spent).
 * - 257th larger intent evicts a smaller unused intent so large commands (e.g. GRAPH_OPEN) still send.
 */
static void
glink_intents_capacity_and_dup(void)
{
	struct glink_channel *ch;
	uint32_t pair[2];
	uint8_t msg[512];

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	gpr_reset_state();
	adsp_no_apr = true;
	channel_opened(CHANNEL_GPR, 6);
	ch = &glink.channel[CHANNEL_GPR];

	/* Feed 256 small (128 B) intents one batch at a time (including crossing 65 and hitting 256) */
	for (uint32_t id = 1; id <= 256; id++) {
		pair[0] = 128u;
		pair[1] = id;
		dsp_says(GLINK_INTENT, 6, 1, pair, sizeof(pair));
		if (id == 65 || id == 256) {
			pump();
		}
	}
	unsigned count = 0;
	for (unsigned n = 0; n < 256; n++) {
		count += ch->their_intents[n].there;
	}
	CHECK(count == 256, "all 256 remote intents stored: %u", count);

	/* Mark intent 10 in_use and re-advertise id 10: must remain in_use=true */
	ch->their_intents[9].in_use = true;
	pair[0] = 256u;
	pair[1] = ch->their_intents[9].id;
	dsp_says(GLINK_INTENT, 6, 1, pair, sizeof(pair));
	pump();
	CHECK(ch->their_intents[9].in_use && ch->their_intents[9].size == 128u,
	    "duplicate advertisement preserved in_use=%d size=%u", ch->their_intents[9].in_use, ch->their_intents[9].size);

	/* 257th intent is 1024 B: must evict a smaller unused 128 B slot, preserving in_use slot 9 */
	pair[0] = 1024u;
	pair[1] = 257u;
	dsp_says(GLINK_INTENT, 6, 1, pair, sizeof(pair));
	pump();
	bool found_257 = false;
	for (unsigned n = 0; n < 256; n++) {
		if (ch->their_intents[n].there && ch->their_intents[n].id == 257u && ch->their_intents[n].size == 1024u) {
			found_257 = true;
		}
	}
	CHECK(found_257, "257th larger intent (1024 B) retained by evicting smaller unused intent");
	CHECK(ch->their_intents[9].in_use, "occupied intent was not evicted");
	memset(msg, 0x5a, sizeof(msg));
	CHECK(glink_send_gen(ch, msg, sizeof(msg), ch->openings, false) == 0, "512 B send uses evicted-in 1024 B intent");
}

/*
 * A send pinned to opening 1 must fail with ENOTCONN if the channel closes and reopens to opening 2
 * while waiting for an intent; stale opening / wrong-domain packets must not reach gpr_events.
 */
static void
gpr_reopen_during_send_and_stale_event(void)
{
	struct {
		struct gpr_header hdr;
		uint32_t word0;
	} evt;
	uint8_t payload[64];
	int err;

	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	gpr_reset_state();
	adsp_no_apr = true;
	channel_opened(CHANNEL_GPR, 6);
	uint32_t opening1 = glink.channel[CHANNEL_GPR].openings;
	CHECK(opening1 == 1, "opening 1");

	/* Close and reopen to opening 2 before sending with expected_opening = 1 */
	dsp_says(GLINK_CLOSE, 6, 0, NULL, 0);
	pump();
	dsp_says(GLINK_OPEN, 7, 10, "adsp_apps", 10);
	pump();
	dsp_says(GLINK_OPEN_ACK, glink.channel[CHANNEL_GPR].ours, 0, NULL, 0);
	uint32_t intents[2] = { 0x400, 1 };
	dsp_says(GLINK_INTENT, 7, 1, intents, sizeof(intents));
	pump();
	CHECK(glink.channel[CHANNEL_GPR].openings == 2, "reopened to opening 2");

	memset(payload, 0, sizeof(payload));
	err = glink_send_gen(&glink.channel[CHANNEL_GPR], payload, sizeof(payload), opening1, false);
	CHECK(err == ENOTCONN, "send pinned to opening 1 rejected on opening 2 (err=%d)", err);

	/* Audio send cancellation wakes/fails immediately with ECANCELED */
	hakios_adsp_audio_cancel(true);
	err = glink_send_gen(&glink.channel[CHANNEL_GPR], payload, sizeof(payload), 2, true);
	CHECK(err == ECANCELED, "cancelable audio send returns ECANCELED (err=%d)", err);
	hakios_adsp_audio_cancel(false);

	/* Stale opening (1 != 2) and wrong domain must NOT reach gpr_events */
	gpr_event_count = 0;
	gpr_event_try_sync = false;
	hakios_adsp_gpr_events(test_gpr_event);
	memset(&evt, 0, sizeof(evt));
	evt.hdr.field = GPR_HDR_FIELD(sizeof(evt));
	evt.hdr.dest_domain = GPR_DOMAIN_APPS;
	evt.hdr.src_domain = GPR_DOMAIN_ADSP;
	evt.hdr.src_port = 0x4001u;
	evt.hdr.dest_port = 0x2001u;
	evt.hdr.token = 0x40000100u;
	evt.hdr.opcode = 0x02001004u;
	evt.word0 = 0x1234u;
	gpr_input((const uint8_t *)&evt, sizeof(evt), 1); /* stale opening */
	CHECK(gpr_event_count == 0, "stale opening event dropped (%u)", gpr_event_count);

	evt.hdr.src_domain = GPR_DOMAIN_APPS; /* wrong source domain */
	gpr_input((const uint8_t *)&evt, sizeof(evt), 2);
	CHECK(gpr_event_count == 0, "wrong domain event dropped (%u)", gpr_event_count);

	evt.hdr.src_domain = GPR_DOMAIN_ADSP;
	gpr_input((const uint8_t *)&evt, sizeof(evt), 2);
	CHECK(gpr_event_count == 1 && gpr_event_word0 == 0x1234u, "valid opening 2 event delivered (%u)", gpr_event_count);
	hakios_adsp_gpr_events(NULL);
}

/*
 * link_thread 2-tier idle poll backoff (3 rounds fast 1 ms -> 8 ms -> 25 ms deep idle)
 * and instant link_nudge() wakeup via link_nudge_seq.
 */
static void
link_thread_idle_backoff(void)
{
	uint32_t seq_before;
	thread_t lthread;

	CHECK(LINK_FAST_IDLE_ROUNDS == 3u && LINK_DEEP_IDLE_ROUNDS == 12u &&
	    LINK_IDLE_POLL_MS == 8u && LINK_DEEP_IDLE_POLL_MS == 25u,
	    "link backoff constants: fast=%u deep=%u mid_ms=%u deep_ms=%u",
	    LINK_FAST_IDLE_ROUNDS, LINK_DEEP_IDLE_ROUNDS, LINK_IDLE_POLL_MS, LINK_DEEP_IDLE_POLL_MS);

	/* Pure schedule checks */
	CHECK(link_poll_ms(0u, 0u, true) == 0u && link_poll_ms(2u, 0u, true) == 0u,
	    "fast spin for rounds 0..2");
	CHECK(link_poll_ms(3u, 0u, true) == 8u && link_poll_ms(11u, 0u, true) == 8u,
	    "8 ms poll for rounds 3..11");
	CHECK(link_poll_ms(12u, 0u, true) == 25u && link_poll_ms(50u, 0u, true) == 25u,
	    "25 ms deep-idle poll for rounds >= 12");
	CHECK(link_poll_ms(20u, 1u, true) == 0u, "sync waiters force fast 1 ms spin");
	CHECK(link_poll_ms(20u, 0u, false) == 0u, "link bring-up (!up) stays fast");

	/* Live link_thread starts, backs off into deep idle, wakes on link_nudge(), and stops cleanly */
	phone();
	shared_memory();
	glink_queues();
	link_taken_up();
	link_wanted = link_runs = true;
	CHECK(kernel_thread_start(link_thread, NULL, &lthread) == KERN_SUCCESS, "link thread");
	thread_deallocate(lthread);
	usleep(80000);
	seq_before = __atomic_load_n(&link_nudge_seq, __ATOMIC_ACQUIRE);
	link_nudge();
	CHECK(__atomic_load_n(&link_nudge_seq, __ATOMIC_ACQUIRE) == seq_before + 1u,
	    "link_nudge incremented link_nudge_seq");
	link_stop();
	CHECK(!link_runs, "link thread stopped cleanly after backoff and nudge");
}

static const struct {
	const char *name;
	void (*run)(void);
} scenarios[] = {
	{ "intent_answer_own_channel", intent_answer_own_channel },
	{ "intent_told_again", intent_told_again },
	{ "dsp_gives_up", dsp_gives_up },
	{ "dsp_text_filtered", dsp_text_filtered },
	{ "qrtr_hello_again", qrtr_hello_again },
	{ "gpr_spf_and_events", gpr_spf_and_events },
	{ "gpr_malformed_and_races", gpr_malformed_and_races },
	{ "gpr_close_reopen_invalidates", gpr_close_reopen_invalidates },
	{ "glink_intents_capacity_and_dup", glink_intents_capacity_and_dup },
	{ "gpr_reopen_during_send_and_stale_event", gpr_reopen_during_send_and_stale_event },
	{ "link_thread_idle_backoff", link_thread_idle_backoff },
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
