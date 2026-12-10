    .text
    .global _start

# 1 * 1 = 1 (xored: 0)
# 0 * 0 = 1 (xored: 0)
# 1 * 0 = -1 (xored: 1)
# t = x ^ y
# result = 10, true_result = (32 - popcount(t)) + popcount(t) = 32 - popcount(t) * 2
# t = 0101 = 0 * 2^3 + 1 * 2^2 + 0 * 2^1 + 1 * 2^0
/*
in = 0x1c200000
out = 0x1c400000
count = 0x40000
while count != 0:
    result = 0
    load_word(x, in)
    in += 4
    load_word(y, in)
    in += 4 # com
    inner_count = 32 # com
    t = x xor y

    # popcount算法
    val = (t >> 1) & 0x55555555
    t -= val

    val = (t >> 2) & 0x33333333
    t = (t & 0x33333333) + val

    # val = t >> 4; 
    t = (t + val) & 0x0f0f0f0f
    # 结束

    t *= 0x02020202
    t >>= 24
    # 得到popcount(x xor y) * 2

    true_result = 32 - t
    # cal complete
    store_word(result, out)
    out += 4
    count-- # com
*/
_start:
    li.w $t0, 0x55555555
    li.w $t1, 0x33333333
    li.w $t2, 0x0f0f0f0f
    li.w $t3, 0x02020202

    li.w $t4, 32
    li.w $t5, 0x1c200000
    li.w $t6, 0x1c400000
    li.w $t7, 0x40000
    start_loop:
        li.w $t8, 0
        ld.w $a0, $t5, 0
        addi.w $t5, $t5, 4
        ld.w $a1, $t5, 0
        addi.w $t5, $t5, 4
        xor $a2, $a0, $a1
        start_inner_pop:
            srli.w $a3, $a2, 1
            and $a3, $a3, $t0
            sub.w $a2, $a2, $a3

            srli.w $a3, $a2, 2
            and $a3, $a3, $t1
            and $a2, $a2, $t1
            add.w $a2, $a2, $a3

            srli.w $a3, $a2, 4
            add.w $a2, $a2, $a3
            and $a2, $a2, $t2
        end_inner_pop:
        # extract top byte
        mul.w $a2, $a2, $t3
        srli.w $a2, $a2, 24
        # finish extract
        # slli.w result, result, 1 # result * 2
        sub.w $a4, $t4, $a2 # 32 - pop(t) * 2
        # finish one vector cal
        st.w $a4, $t6, 0
        addi.w $t6, $t6, 4
    end_loop:
        addi.w $t7, $t7, -1
        bne $t7, $zero, start_loop
    jirl $zero, $ra, 0 # jr $ra
